/*
 * Copyright (c) 2013-2017 TRUSTONIC LIMITED
 * All Rights Reserved.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#include <linux/types.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/workqueue.h>
#include <linux/err.h>
#include <linux/mm.h>
#include <crypto/sha1.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/sched/clock.h>	/* local_clock */
#include <linux/sched/task.h>	/* put_task_struct */

#include "public/mc_user.h"
#include "public/mc_admin.h"

#include <linux/uidgid.h>
#include "main.h"
#include "admin.h"		/* mc_is_admin_tgid */
#include "mmu.h"
#include "mcp.h"
#include "client.h"		/* *cbuf* */
#include "session.h"
#include "mci/mcimcp.h"		/* WSM_INVALID */

struct wsm {
	/* Buffer NWd addr (uva or kva, used only for lookup) */
	uintptr_t		va;
	/* buffer length */
	u32			len;
	/* Buffer SWd addr */
	u32			sva;
	/* mmu L2 table */
	struct tee_mmu		*mmu;
	/* possibly a pointer to a cbuf */
	struct cbuf		*cbuf;
	/* list node */
	struct list_head	list;
};

/* Cleanup for GP TAs, implemented as a worker to not impact other sessions */
static void session_close_worker(struct work_struct *work)
{
	struct mcp_session *mcp_session;
	struct tee_session *session;

	mcp_session = container_of(work, struct mcp_session, close_work);
	mc_dev_devel("session %x worker", mcp_session->id);
	session = container_of(mcp_session, struct tee_session, mcp_session);
	/* The exit code can come twice */
	if (mcp_session->state == MCP_SESSION_CLOSED)
		return;

	/* If the TA needs more time, its exit code starts the worker again */
	if (mcp_close_session(mcp_session) != -EAGAIN)
		complete(&session->close_completion);
}

static struct wsm *wsm_create(struct tee_session *session, uintptr_t va,
			      u32 len)
{
	struct wsm *wsm;

	/* Allocate structure */
	wsm = kzalloc(sizeof(*wsm), GFP_KERNEL);
	if (!wsm)
		return ERR_PTR(-ENOMEM);

	wsm->mmu = client_mmu_create(session->client, va, len, &wsm->cbuf);
	if (IS_ERR(wsm->mmu)) {
		int ret = PTR_ERR(wsm->mmu);

		kfree(wsm);
		return ERR_PTR(ret);
	}

	/* Increment debug counter */
	atomic_inc(&g_ctx.c_wsms);
	wsm->va = va;
	wsm->len = len;
	mc_dev_devel("created wsm %p: mmu %p cbuf %p va %lx len %u\n",
		     wsm, wsm->mmu, wsm->cbuf, wsm->va, wsm->len);
	return wsm;
}

/*
 * Free a WSM object, must be called under the session's wsms_lock
 */
static void wsm_free(struct tee_session *session, struct wsm *wsm)
{
	/* Free MMU table */
	client_mmu_free(session->client, wsm->va, wsm->mmu, wsm->cbuf);
	/* Delete wsm object */
	mc_dev_devel("freed wsm %p: mmu %p cbuf %p va %lx len %u sva %x\n",
		     wsm, wsm->mmu, wsm->cbuf, wsm->va, wsm->len, wsm->sva);
	kfree(wsm);
	/* Decrement debug counter */
	atomic_dec(&g_ctx.c_wsms);
}

static int hash_path_and_data(struct task_struct *task, u8 *hash,
			      const void *data, unsigned int data_len)
{
	struct file *exe_file;
	struct sha1_ctx ctx;
	char *buf;
	char *path;
	int ret = 0;

	buf = (char *)__get_free_page(GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	exe_file = get_task_exe_file(task);
	if (!exe_file) {
		ret = -ENOENT;
		goto end;
	}

	path = d_path(&exe_file->f_path, buf, PAGE_SIZE);
	fput(exe_file);
	if (IS_ERR(path)) {
		ret = PTR_ERR(path);
		goto end;
	}

	mc_dev_devel("process path = %s\n", path);
	sha1_init(&ctx);
	sha1_update(&ctx, path, strlen(path));
	if (data)
		sha1_update(&ctx, data, data_len);
	sha1_final(&ctx, hash);

end:
	free_page((unsigned long)buf);
	return ret;
}

/*
 * groups_search is not EXPORTed so copied from kernel/groups.c
 * a simple bsearch
 */
static int has_group(const struct cred *cred, gid_t id_gid)
{
	const struct group_info *group_info = cred->group_info;
	unsigned int left, right;
	kgid_t gid = KGIDT_INIT(id_gid);

	if (gid_eq(gid, cred->fsgid) || gid_eq(gid, cred->egid))
		return 1;

	if (!group_info)
		return 0;

	left = 0;
	right = group_info->ngroups;
	while (left < right) {
		unsigned int mid = (left + right) / 2;

		if (gid_gt(gid, group_info->gid[mid]))
			left = mid + 1;
		else if (gid_lt(gid, group_info->gid[mid]))
			right = mid;
		else
			return 1;
	}
	return 0;
}

static int check_prepare_identity(const struct mc_identity *identity,
				  struct identity *mcp_identity)
{
	struct mc_identity *mcp_id = (struct mc_identity *)mcp_identity;
	u8 hash[SHA1_DIGEST_SIZE];
	bool application = false;
	const void *data;
	unsigned int data_len;
	struct task_struct *task;
	int ret = 0;

	/* Mobicore doesn't support GP client authentication. */
	if (!g_ctx.f_client_login &&
	    (identity->login_type != LOGIN_PUBLIC)) {
		mc_dev_err("Unsupported login type %d\n", identity->login_type);
		return -EINVAL;
	}

	/* Only proxy can provide a PID */
	if (identity->pid) {
		if (!mc_is_admin_tgid(current->tgid)) {
			mc_dev_err("Incorrect PID %d\n", current->tgid);
			return -EPERM;
		}
		rcu_read_lock();
		task = pid_task(find_vpid(identity->pid), PIDTYPE_PID);
		if (!task) {
			rcu_read_unlock();
			mc_dev_err("No task for PID %d\n", identity->gid);
			return -EINVAL;
		}
	} else {
		rcu_read_lock();
		task = current;
	}
	get_task_struct(task);

	/* Copy login type */
	mcp_identity->login_type = identity->login_type;

	/* Fill in uid field */
	if ((identity->login_type == LOGIN_USER) ||
	    (identity->login_type == LOGIN_USER_APPLICATION)) {
		/* Set euid and ruid of the process. */
		mcp_id->uid.euid = __kuid_val(task_euid(task));
		mcp_id->uid.ruid = __kuid_val(task_uid(task));
	}

	/* Check gid field */
	if ((identity->login_type == LOGIN_GROUP) ||
	    (identity->login_type == LOGIN_GROUP_APPLICATION)) {
		const struct cred *cred = __task_cred(task);

		/*
		 * Check if gid is one of: egid of the process, its rgid or one
		 * of its supplementary groups
		 */
		if (!has_group(cred, identity->gid)) {
			rcu_read_unlock();
			mc_dev_err("group %d not allowed\n", identity->gid);
			ret = -EACCES;
			goto out;
		}

		mc_dev_devel("group %d found\n", identity->gid);
		mcp_id->gid = identity->gid;
	}
	rcu_read_unlock();

	switch (identity->login_type) {
	case LOGIN_PUBLIC:
	case LOGIN_USER:
	case LOGIN_GROUP:
		break;
	case LOGIN_APPLICATION:
		application = true;
		data = NULL;
		data_len = 0;
		break;
	case LOGIN_USER_APPLICATION:
		application = true;
		data = &mcp_id->uid;
		data_len = sizeof(mcp_id->uid);
		break;
	case LOGIN_GROUP_APPLICATION:
		application = true;
		data = &identity->gid;
		data_len = sizeof(identity->gid);
		break;
	default:
		/* Any other login_type value is invalid. */
		mc_dev_err("Invalid login type %d\n", identity->login_type);
		ret = -EINVAL;
		goto out;
	}

	if (application) {
		if (hash_path_and_data(task, hash, data, data_len)) {
			mc_dev_devel("error in hash calculation\n");
			ret = -EAGAIN;
			goto out;
		}

		memcpy(&mcp_id->login_data, hash, sizeof(mcp_id->login_data));
	}

out:
	put_task_struct(task);
	return ret;
}

/*
 * Create a session object.
 * Note: object is not attached to client yet.
 */
struct tee_session *session_create(struct tee_client *client, bool is_gp,
				   struct mc_identity *identity)
{
	struct tee_session *session;
	struct identity mcp_identity;

	if (is_gp) {
		/* Check identity method and data. */
		int ret = check_prepare_identity(identity, &mcp_identity);

		if (ret)
			return ERR_PTR(ret);
	}

	/* Allocate session object */
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session)
		return ERR_PTR(-ENOMEM);

	/* Increment debug counter */
	atomic_inc(&g_ctx.c_sessions);
	mutex_init(&session->close_lock);
	init_completion(&session->close_completion);
	/* Initialise object members */
	mcp_session_init(&session->mcp_session, is_gp, &mcp_identity);
	INIT_WORK(&session->mcp_session.close_work, session_close_worker);
	client_get(client);
	session->client = client;
	kref_init(&session->kref);
	INIT_LIST_HEAD(&session->list);
	mutex_init(&session->wsms_lock);
	INIT_LIST_HEAD(&session->wsms);
	mc_dev_devel("created session %p: client %p\n",
		     session, session->client);
	return session;
}

int session_open(struct tee_session *session, const struct tee_object *obj,
		 const struct tee_mmu *obj_mmu, uintptr_t tci, size_t len)
{
	struct mcp_buffer_map map;

	tee_mmu_buffer(obj_mmu, &map);
	/* Create wsm object for tci */
	if (tci && len) {
		struct wsm *wsm;
		struct mcp_buffer_map tci_map;
		int ret = 0;

		wsm = wsm_create(session, tci, len);
		if (IS_ERR(wsm))
			return PTR_ERR(wsm);

		tee_mmu_buffer(wsm->mmu, &tci_map);
		ret = mcp_open_session(&session->mcp_session, obj, &map,
				       &tci_map);
		if (ret) {
			wsm_free(session, wsm);
			return ret;
		}

		mutex_lock(&session->wsms_lock);
		list_add_tail(&wsm->list, &session->wsms);
		mutex_unlock(&session->wsms_lock);
		return 0;
	}

	if (tci || len) {
		mc_dev_err("Tci pointer and length are incoherent\n");
		return -EINVAL;
	}

	return mcp_open_session(&session->mcp_session, obj, &map, NULL);
}

/*
 * Close TA and unreference session object.
 * Object will be freed if reference reaches 0.
 * Session object is assumed to have been removed from main list, which means
 * that session_close cannot be called anymore.
 */
int session_close(struct tee_session *session)
{
	int ret = 0;

	mutex_lock(&session->close_lock);
	switch (mcp_close_session(&session->mcp_session)) {
	case 0:
		break;
	case -EAGAIN:
		/*
		 * GP TAs need time to close. The "TA closed" notification shall
		 * trigger the session_close_worker which will unblock us
		 */
		mc_dev_devel("wait for session %x worker",
			     session->mcp_session.id);
		wait_for_completion(&session->close_completion);
		/* A second exit code may have queued it again */
		cancel_work_sync(&session->mcp_session.close_work);
		if (session->mcp_session.state == MCP_SESSION_CLOSED)
			break;
		fallthrough;
	default:
		mc_dev_err("failed to close session %x in SWd\n",
			   session->mcp_session.id);
		ret = -EPERM;
	}
	mutex_unlock(&session->close_lock);

	if (ret)
		return ret;

	mc_dev_devel("closed session %x", session->mcp_session.id);
	/* Remove session from client's closing list */
	mutex_lock(&session->client->sessions_lock);
	list_del(&session->list);
	mutex_unlock(&session->client->sessions_lock);

	/* Remove the ref we took on creation */
	session_put(session);
	return ret;
}

/*
 * Free session object and all objects it contains (wsm).
 */
static void session_release(struct kref *kref)
{
	struct tee_session *session;
	struct wsm *wsm, *next;

	/* Remove remaining shared buffers (unmapped in SWd by mcp_close) */
	session = container_of(kref, struct tee_session, kref);
	list_for_each_entry_safe(wsm, next, &session->wsms, list) {
		mc_dev_devel("session %p: free wsm %p\n", session, wsm);
		if (wsm->sva)
			atomic_dec(&g_ctx.c_maps);

		wsm_free(session, wsm);
	}

	mc_dev_devel("freed session %p: client %p id %x\n",
		     session, session->client, session->mcp_session.id);
	client_put(session->client);
	kfree(session);
	/* Decrement debug counter */
	atomic_dec(&g_ctx.c_sessions);
}

/*
 * Unreference session.
 * Free session object if reference reaches 0.
 */
int session_put(struct tee_session *session)
{
	return kref_put(&session->kref, session_release);
}

/*
 * Session is to be removed from NWd records as SWd is dead
 */
int session_kill(struct tee_session *session)
{
	mcp_kill_session(&session->mcp_session);
	return session_put(session);
}

/*
 * Send a notification to TA
 */
int session_notify_swd(struct tee_session *session)
{
	if (!session) {
		mc_dev_err("Session pointer is null\n");
		return -EINVAL;
	}

	return mcp_notify(&session->mcp_session);
}

/*
 * Read and clear last notification received from TA
 */
s32 session_exitcode(struct tee_session *session)
{
	return mcp_session_exitcode(&session->mcp_session);
}

static inline int wsm_debug_structs(struct kasnprintf_buf *buf, struct wsm *wsm)
{
	ssize_t ret;

	ret = kasnprintf(buf,
			 "\t\twsm %p: mmu %pK cbuf %pK va %pK len %u sva %x\n",
			 wsm, wsm->mmu, wsm->cbuf, (void *)wsm->va, wsm->len, wsm->sva);
	if (ret < 0)
		return ret;

	if (wsm->mmu) {
		ret = tee_mmu_debug_structs(buf, wsm->mmu);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/*
 * Share buffers with SWd and add corresponding WSM objects to session.
 */
int session_wsms_add(struct tee_session *session,
		     struct mc_ioctl_buffer *bufs)
{
	struct wsm *wsms[MC_MAP_MAX] = { 0 };
	struct mcp_buffer_map maps[MC_MAP_MAX];
	int i, ret = 0;
	bool at_least_one = false;

	/* Check parameters */
	if (!session)
		return -ENXIO;

	/* Create MMU and map for each buffer */
	for (i = 0; i < MC_MAP_MAX; i++) {
		if (!bufs[i].va) {
			maps[i].type = WSM_INVALID;
			continue;
		}

		wsms[i] = wsm_create(session, bufs[i].va, bufs[i].len);
		if (IS_ERR(wsms[i])) {
			ret = PTR_ERR(wsms[i]);
			mc_dev_err("maps[%d] va=%llx create failed: %d\n",
				   i, bufs[i].va, ret);
			goto err;
		}

		tee_mmu_buffer(wsms[i]->mmu, &maps[i]);
		mc_dev_devel("maps[%d] va=%llx: t:%u a:%llx o:%u l:%u\n",
			     i, bufs[i].va, maps[i].type, maps[i].phys_addr,
			     maps[i].offset, maps[i].length);
		at_least_one = true;
	}

	if (!at_least_one) {
		mc_dev_err("no buffers to map\n");
		return -EINVAL;
	}

	/* Map buffers */
	if (g_ctx.f_multimap) {
		/* Send MCP message to map buffers in SWd */
		ret = mcp_multimap(session->mcp_session.id, maps);
		if (ret) {
			mc_dev_err("multimap failed: %d\n", ret);
			goto err;
		}

		for (i = 0; i < MC_MAP_MAX; i++) {
			if (!wsms[i])
				continue;

			wsms[i]->sva = maps[i].secure_va;
			atomic_inc(&g_ctx.c_maps);
		}
	} else {
		/* Map each buffer */
		for (i = 0; i < MC_MAP_MAX; i++) {
			if (!wsms[i])
				continue;

			/* Send MCP message to map buffer in SWd */
			ret = mcp_map(session->mcp_session.id, &maps[i]);
			if (ret) {
				mc_dev_err("maps[%d] va=%llx map failed: %d\n",
					   i, bufs[i].va, ret);
				break;
			}

			wsms[i]->sva = maps[i].secure_va;
			atomic_inc(&g_ctx.c_maps);
		}

		/* Unmap what was mapped on failure */
		if (ret) {
			for (i = 0; i < MC_MAP_MAX; i++) {
				if (!wsms[i] || !wsms[i]->sva)
					continue;

				if (mcp_unmap(session->mcp_session.id,
					      &maps[i]))
					mc_dev_err("unmap failed: %d\n", ret);
				else
					atomic_dec(&g_ctx.c_maps);
			}

			goto err;
		}
	}

	for (i = 0; i < MC_MAP_MAX; i++) {
		if (!wsms[i])
			continue;

		/* Store WSM into session */
		mutex_lock(&session->wsms_lock);
		list_add_tail(&wsms[i]->list, &session->wsms);
		mutex_unlock(&session->wsms_lock);
		bufs[i].sva = wsms[i]->sva;
		mc_dev_devel("maps[%d] va=%llx map'd len=%u sva=%llx\n",
			     i, bufs[i].va, bufs[i].len, bufs[i].sva);
	}

	return 0;

err:
	for (i = 0; i < MC_MAP_MAX; i++)
		if (!IS_ERR_OR_NULL(wsms[i]))
			wsm_free(session, wsms[i]);

	return ret;
}

static inline struct wsm *wsm_find(struct tee_session *session, uintptr_t sva)
{
	struct wsm *wsm;

	list_for_each_entry(wsm, &session->wsms, list)
		if (wsm->sva == sva)
			return wsm;

	return NULL;
}

/*
 * Stop sharing buffers and delete corrsponding WSM objects.
 */
int session_wsms_remove(struct tee_session *session,
			const struct mc_ioctl_buffer *bufs)
{
	struct wsm *wsms[MC_MAP_MAX] = { 0 };
	struct mcp_buffer_map maps[MC_MAP_MAX];
	int i, j, ret = 0;
	bool at_least_one = false;

	if (!session) {
		mc_dev_err("session pointer is null\n");
		return -EINVAL;
	}

	mutex_lock(&session->wsms_lock);

	/* Find, check and map buffer */
	for (i = 0; i < MC_MAP_MAX; i++) {
		struct wsm *wsm;

		if (!bufs[i].va) {
			maps[i].secure_va = 0;
			continue;
		}

		wsm = wsm_find(session, bufs[i].sva);
		if (!wsm) {
			ret = -EINVAL;
			mc_dev_err("maps[%d] va=%llx sva=%llx not found\n",
				   i, bufs[i].va, bufs[i].sva);
			goto out;
		}

		/* Check VA */
		if (wsm->va != bufs[i].va) {
			ret = -EINVAL;
			mc_dev_err("maps[%d] va=%llx does not match %lx\n",
				   i, bufs[i].va, wsm->va);
			goto out;
		}

		/* Check length */
		if (wsm->len != bufs[i].len) {
			ret = -EINVAL;
			mc_dev_err("maps[%d] va=%llx len mismatch: %u != %u\n",
				   i, bufs[i].va, wsm->len, bufs[i].len);
			goto out;
		}

		/* It is freed below, so it must not be here twice */
		for (j = 0; j < i; j++) {
			if (wsms[j] == wsm) {
				ret = -EINVAL;
				mc_dev_err("maps[%d] and maps[%d] are the same\n",
					   j, i);
				goto out;
			}
		}

		wsms[i] = wsm;
		tee_mmu_buffer(wsms[i]->mmu, &maps[i]);
		maps[i].secure_va = wsms[i]->sva;
		mc_dev_devel("maps[%d] va=%llx: t:%u a:%llx o:%u l:%u s:%llx\n",
			     i, bufs[i].va, maps[i].type, maps[i].phys_addr,
			     maps[i].offset, maps[i].length, maps[i].secure_va);
		at_least_one = true;
	}

	if (!at_least_one) {
		ret = -EINVAL;
		mc_dev_err("no buffers to unmap\n");
		goto out;
	}

	if (g_ctx.f_multimap) {
		/* Send MCP command to unmap buffers in SWd */
		ret = mcp_multiunmap(session->mcp_session.id, maps);
		if (ret) {
			mc_dev_err("mcp_multiunmap failed: %d\n", ret);
		} else {
			for (i = 0; i < MC_MAP_MAX; i++)
				if (maps[i].secure_va)
					atomic_dec(&g_ctx.c_maps);
		}
	} else {
		for (i = 0; i < MC_MAP_MAX; i++) {
			if (!maps[i].secure_va)
				continue;

			/* Send MCP command to unmap buffer in SWd */
			ret = mcp_unmap(session->mcp_session.id, &maps[i]);
			if (ret) {
				mc_dev_err(
					"maps[%d] va=%llx unmap failed: %d\n",
					i, bufs[i].va, ret);
				/* Keep going */
			} else {
				atomic_dec(&g_ctx.c_maps);
			}
		}
	}

	for (i = 0; i < MC_MAP_MAX; i++) {
		if (!wsms[i])
			continue;

		/* Remove wsm from its parent session's list */
		list_del(&wsms[i]->list);
		/* Free wsm */
		wsm_free(session, wsms[i]);
		mc_dev_devel("maps[%d] va=%llx unmap'd len=%u sva=%llx\n",
			     i, bufs[i].va, bufs[i].len, bufs[i].sva);
	}

out:
	mutex_unlock(&session->wsms_lock);
	return ret;
}

/*
 * Sleep until next notification from SWd.
 */
int session_waitnotif(struct tee_session *session, s32 timeout,
		      bool silent_expiry)
{
	return mcp_session_waitnotif(&session->mcp_session, timeout,
				     silent_expiry);
}

int session_debug_structs(struct kasnprintf_buf *buf,
			  struct tee_session *session, bool is_closing)
{
	struct wsm *wsm;
	s32 exit_code;
	int ret;

	exit_code = mcp_session_exitcode(&session->mcp_session);
	ret = kasnprintf(buf, "\tsession %pK [%d]: %x %s ec %d%s\n", session,
			 kref_read(&session->kref), session->mcp_session.id,
			 session->mcp_session.is_gp ? "GP" : "MC", exit_code,
			 is_closing ? " <closing>" : "");
	if (ret < 0)
		return ret;

	/* WMSs */
	mutex_lock(&session->wsms_lock);
	if (list_empty(&session->wsms))
		goto done;

	list_for_each_entry(wsm, &session->wsms, list) {
		ret = wsm_debug_structs(buf, wsm);
		if (ret < 0)
			goto done;
	}

done:
	mutex_unlock(&session->wsms_lock);
	if (ret < 0)
		return ret;

	return 0;
}
