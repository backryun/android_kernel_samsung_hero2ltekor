// SPDX-License-Identifier: GPL-2.0
//
// Sound card of the Samsung Galaxy S7 and S7 edge (Exynos 8890, "hero"):
// I2S0 of the SoC's audio block on AIF1 of the Cirrus Logic CS47L91.
//
// Modelled on tm2_wm5110.c.  Clocking as in Samsung's machine driver for
// these phones (lucky_arizona.c): the codec provides the bit and frame
// clocks of the link and runs its SYSCLK from FLL1, locked to the 26 MHz
// oscillator clock on MCLK1.
//
// Routed are the headphone output, the earpiece, the microphones and the
// loudspeaker.  Because the card is "fully routed" every codec pin that is
// not named below counts as not connected.  All pins are switched off when
// the card is registered.
//
// The loudspeaker has an amplifier of its own (MAX98506) on AIF4 of the
// codec, a codec to codec link.  Samsung's route to it is AIF1 -> ASRC2 ->
// DSP5 (speaker protection firmware) -> AIF4, with the amplifier's voltage
// and current sense coming back on AIF4 into DSP5.  AIF4, ASRC2 and DSP5
// run in the second clock domain of the codec: ASYNCCLK from FLL2, always
// 48 kHz, and the DSPs need DSPCLK from the always-on FLL.
//
// A codec to codec link is powered by DAPM alone, so is the amplifier
// behind it, and the sense input makes the route a loop that is complete
// without any stream.  Two rules therefore, both enforced here and not
// left to the mixer settings: the pins behind the link are connected only
// while a playback stream is prepared, and the loudspeaker pin only after
// the link, the clocks and DSP5 have been seen running with the amplifier
// still off ("SPK Feed" below).

#include <linux/devm-helpers.h>
#include <linux/mfd/madera/core.h>
#include <linux/mfd/madera/registers.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "i2s.h"
#include "../codecs/madera.h"

/* CLKOUT of the SoC with the 26 MHz oscillator selected */
#define HERO_MCLK1_RATE		26000000U

/* The highest SYSCLK of the codec for each family of sample rates */
#define HERO_SYSCLK_48K		98304000U
#define HERO_SYSCLK_44K1	90316800U

/* The 32.768 kHz clock on MCLK2 */
#define HERO_MCLK2_RATE		32768U

/*
 * The clocks of the loudspeaker route, as in lucky_arizona.c: ASYNCCLK from
 * FLL2, DSPCLK three times the output of the always-on FLL.
 */
#define HERO_ASYNCCLK_RATE	98304000U
#define HERO_FLLAO_RATE		49152000U
#define HERO_DSPCLK_RATE	147456000U

/*
 * AIF4 takes its sample rate from the second sample rate register of the
 * ASYNCCLK domain ("ASYNCCLK rate 2" of the codec's rate controls), which
 * holds 48 kHz: values of MADERA_AIFx_RATE_CTRL and of the sample rate
 * registers.
 */
#define HERO_RATE_ASYNC_2	0x9
#define HERO_SAMPLE_RATE_48K	0x3

/*
 * Clock of the amplifier: its DAI takes the bit clock of the link (clock
 * id 1 of max98925.c) and multiplies it by eight.
 */
#define HERO_AMP_CLK_BCLK	1
#define HERO_AMP_SYSCLK		12288000U

/* DSP5, counted from 0, runs the speaker protection */
#define HERO_SPK_DSP		4

/*
 * The speaker protection firmware (Maxim DSM, firmware 0x90000 with the one
 * algorithm 0xf001) takes two values measured for this loudspeaker in the
 * factory: its DC resistance and the temperature it was measured at.  The
 * stock kernel writes them into DSP5 whenever the amplifier is switched on
 * (lucky_dsm_cal_apply() in lucky_arizona.c, registers 0x2A005C and
 * 0x2A0182).  Here they are words of the algorithm's X memory, counted from
 * where the firmware says that memory begins, and the values come from user
 * space through two controls.
 */
#define HERO_DSM_FW_ID		0x90000
#define HERO_DSM_ALG_ID		0xf001
#define HERO_DSM_XM_RDC		8
#define HERO_DSM_XM_TEMP	155
#define HERO_DSM_VAL_MAX	0xffffff

enum { HERO_DSM_RDC, HERO_DSM_TEMP, HERO_DSM_NUM };

/*
 * Microphone biases as in the stock device tree (wlf,micbias1 and
 * wlf,micbias2: level in mV, no external capacitor, soft start, regulated):
 * MICBIAS1, the headset microphone, 2.8 V; MICBIAS2, the two digital
 * microphones, 1.8 V.  The mainline codec driver has no property for this
 * and leaves both in bypass mode, at the level of MICVDD.  The two bits
 * below are not in the mainline register header; they are those of every
 * codec of the family (ARIZONA_MICB1_BYPASS, ARIZONA_MICB1_RATE).
 */
#define HERO_MICB_BYPASS	0x0002
#define HERO_MICB_RATE		0x0008
#define HERO_MICB_MASK		(MADERA_MICB1_EXT_CAP_MASK | \
				 MADERA_MICB1_LVL_MASK | HERO_MICB_RATE | \
				 HERO_MICB_BYPASS)
#define HERO_MICB_MV(mv)	((((mv) - 1500) / 100) << MADERA_MICB1_LVL_SHIFT)

struct hero_audio_priv {
	struct snd_soc_card *card;
	struct snd_soc_component *codec;
	unsigned int sysclk_rate;

	/* The link to the amplifier, NULL if the board has none */
	struct snd_soc_pcm_runtime *amp_rtd;
	struct work_struct spk_work;

	/* Loudspeaker state, under the DAPM mutex of the card */
	bool spk_switch;	/* "SPK Switch" */
	bool spk_out;		/* "SPK Output Switch" */
	bool spk_stream;	/* a playback stream is prepared */
	bool spk_feed;		/* "SPK Feed" is connected */
	bool spk_clocks;	/* ASYNCCLK and DSPCLK are running */
	bool spk_feed_on;	/* "SPK Feed" is powered */
	bool spk_ok;		/* ... and the route was found in order */

	/* "DSM Rdc" and "DSM Temp", 0 = not given: firmware defaults */
	unsigned int dsm_cal[HERO_DSM_NUM];
};

static int hero_start_sysclk(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	int ret;

	if (!priv->codec || !priv->sysclk_rate)
		return 0;

	ret = snd_soc_component_set_pll(priv->codec, MADERA_FLL1_REFCLK,
					MADERA_FLL_SRC_MCLK1, HERO_MCLK1_RATE,
					priv->sysclk_rate);
	if (ret < 0) {
		dev_err(card->dev, "Failed to start FLL1: %d\n", ret);
		return ret;
	}

	ret = snd_soc_component_set_sysclk(priv->codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1,
					   priv->sysclk_rate,
					   SND_SOC_CLOCK_IN);
	if (ret < 0) {
		dev_err(card->dev, "Failed to set SYSCLK source: %d\n", ret);
		return ret;
	}

	return 0;
}

static int hero_stop_sysclk(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	int ret;

	if (!priv->codec)
		return 0;

	ret = snd_soc_component_set_pll(priv->codec, MADERA_FLL1_REFCLK,
					MADERA_FLL_SRC_NONE, 0, 0);
	if (ret < 0) {
		dev_err(card->dev, "Failed to stop FLL1: %d\n", ret);
		return ret;
	}

	/* Forget the rate, so that the next stream may use either family */
	ret = snd_soc_component_set_sysclk(priv->codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1, 0, 0);
	if (ret < 0) {
		dev_err(card->dev, "Failed to clear SYSCLK: %d\n", ret);
		return ret;
	}

	return 0;
}

static void hero_stop_spk_clocks(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);

	if (!priv->codec)
		return;

	priv->spk_clocks = false;

	snd_soc_component_set_pll(priv->codec, MADERA_FLL2_REFCLK,
				  MADERA_FLL_SRC_NONE, 0, 0);
	snd_soc_component_set_sysclk(priv->codec, MADERA_CLK_ASYNCCLK_1,
				     MADERA_CLK_SRC_FLL2, 0, 0);
	snd_soc_component_set_pll(priv->codec, MADERA_FLLAO_REFCLK,
				  MADERA_FLL_SRC_NONE, 0, 0);
	snd_soc_component_set_sysclk(priv->codec, MADERA_CLK_DSPCLK,
				     MADERA_CLK_SRC_FLLAO_HI, 0, 0);
}

static int hero_start_spk_clocks(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	int ret;

	ret = snd_soc_component_set_pll(priv->codec, MADERA_FLL2_REFCLK,
					MADERA_FLL_SRC_MCLK1, HERO_MCLK1_RATE,
					HERO_ASYNCCLK_RATE);
	if (ret < 0)
		goto err;

	ret = snd_soc_component_set_sysclk(priv->codec, MADERA_CLK_ASYNCCLK_1,
					   MADERA_CLK_SRC_FLL2,
					   HERO_ASYNCCLK_RATE,
					   SND_SOC_CLOCK_IN);
	if (ret < 0)
		goto err;

	ret = snd_soc_component_set_pll(priv->codec, MADERA_FLLAO_REFCLK,
					MADERA_FLL_SRC_MCLK2, HERO_MCLK2_RATE,
					HERO_FLLAO_RATE);
	if (ret < 0)
		goto err;

	ret = snd_soc_component_set_sysclk(priv->codec, MADERA_CLK_DSPCLK,
					   MADERA_CLK_SRC_FLLAO_HI,
					   HERO_DSPCLK_RATE, SND_SOC_CLOCK_IN);
	if (ret < 0)
		goto err;

	priv->spk_clocks = true;

	return 0;

err:
	dev_err(card->dev, "Failed to start the speaker clocks: %d\n", ret);
	hero_stop_spk_clocks(card);

	return ret;
}

static void hero_set_pin(struct snd_soc_dapm_context *dapm, const char *pin,
			 bool on)
{
	if (on)
		snd_soc_dapm_enable_pin_unlocked(dapm, pin);
	else
		snd_soc_dapm_disable_pin_unlocked(dapm, pin);
}

/*
 * The only place that connects the two pins behind the amplifier link.
 * "SPK Feed" hangs on the input of the amplifier's DAI: with it the codec
 * route, the link and both DAIs run while the amplifier itself stays off.
 * "SPK", the loudspeaker behind the amplifier's output, follows once the
 * route has been checked (hero_spk_work()) and if "SPK Output Switch"
 * allows it.  Called with the DAPM mutex held.
 */
static void hero_spk_update(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_dapm_context *dapm = &card->dapm;

	priv->spk_feed = priv->amp_rtd && priv->spk_switch && priv->spk_stream;
	if (priv->spk_feed && !priv->spk_clocks &&
	    hero_start_spk_clocks(card) < 0)
		priv->spk_feed = false;

	if (!priv->spk_feed)
		priv->spk_ok = false;

	hero_set_pin(dapm, "SPK Feed", priv->spk_feed);
	hero_set_pin(dapm, "SPK", priv->spk_feed && priv->spk_ok &&
				  priv->spk_out);
	snd_soc_dapm_sync_unlocked(dapm);
}

/* Did the link get its parameters when its widget was powered? */
static bool hero_amp_link_ok(struct hero_audio_priv *priv)
{
	struct snd_pcm_substream *substream =
		priv->amp_rtd->pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;

	/* The core sets the rate last, after hw_params of both DAIs */
	return substream && substream->runtime && substream->runtime->rate;
}

static bool hero_spk_dsp_running(struct hero_audio_priv *priv)
{
	struct madera_priv *madera = snd_soc_component_get_drvdata(priv->codec);
	struct cs_dsp *dsp = &madera->adsp[HERO_SPK_DSP].cs_dsp;
	bool running;

	mutex_lock(&dsp->pwr_lock);
	running = dsp->running;
	mutex_unlock(&dsp->pwr_lock);

	return running;
}

/*
 * Give the running speaker protection the calibration of this loudspeaker,
 * if user space has handed over both values.  The firmware is loaded anew
 * at every start of the DSP, so this is done at every start.  Without the
 * values, or if anything is not as expected, the firmware keeps the
 * defaults it comes with.
 */
static void hero_spk_dsm_cal(struct hero_audio_priv *priv)
{
	static const unsigned int offs[HERO_DSM_NUM] = {
		[HERO_DSM_RDC] = HERO_DSM_XM_RDC,
		[HERO_DSM_TEMP] = HERO_DSM_XM_TEMP,
	};
	struct madera_priv *madera = snd_soc_component_get_drvdata(priv->codec);
	struct cs_dsp *dsp = &madera->adsp[HERO_SPK_DSP].cs_dsp;
	struct device *dev = priv->card->dev;
	struct cs_dsp_alg_region *xm;
	int i, ret = 0;
	u32 val;

	if (!priv->dsm_cal[HERO_DSM_RDC] || !priv->dsm_cal[HERO_DSM_TEMP]) {
		dev_info(dev, "Speaker protection with default calibration\n");
		return;
	}

	mutex_lock(&dsp->pwr_lock);

	xm = cs_dsp_find_alg_region(dsp, WMFW_ADSP2_XM, HERO_DSM_ALG_ID);
	if (!dsp->running || dsp->fw_id != HERO_DSM_FW_ID || !xm) {
		dev_warn(dev,
			 "Speaker calibration not applied: firmware %#x is not the one it is for\n",
			 dsp->fw_id);
		goto out;
	}

	/* The temperature first, as the stock kernel does */
	for (i = HERO_DSM_NUM - 1; i >= 0; i--) {
		ret = cs_dsp_write_data_word(dsp, WMFW_ADSP2_XM,
					     xm->base + offs[i],
					     priv->dsm_cal[i]);
		if (!ret)
			ret = cs_dsp_read_data_word(dsp, WMFW_ADSP2_XM,
						    xm->base + offs[i], &val);
		if (!ret && val != priv->dsm_cal[i])
			ret = -EIO;
		if (ret) {
			dev_warn(dev,
				 "Speaker calibration: word %u not written: %d\n",
				 offs[i], ret);
			goto out;
		}
	}

	dev_info(dev, "Speaker calibration applied: rdc %u, temperature %u\n",
		 priv->dsm_cal[HERO_DSM_RDC], priv->dsm_cal[HERO_DSM_TEMP]);
out:
	mutex_unlock(&dsp->pwr_lock);
}

/*
 * Runs after "SPK Feed" has been powered, that is after the DAPM sequence
 * that started the clocks, gave the link its parameters and started the
 * DSP.  The amplifier is still off.  Only if all of that worked is the
 * loudspeaker pin released; otherwise the stream runs on in silence.
 */
static void hero_spk_work(struct work_struct *work)
{
	struct hero_audio_priv *priv =
		container_of(work, struct hero_audio_priv, spk_work);
	struct snd_soc_card *card = priv->card;

	snd_soc_dapm_mutex_lock(card);

	if (priv->spk_feed_on && !priv->spk_ok) {
		bool link = hero_amp_link_ok(priv);
		bool dsp = hero_spk_dsp_running(priv);

		if (link && dsp && priv->spk_clocks) {
			hero_spk_dsm_cal(priv);
			priv->spk_ok = true;
			dev_info(card->dev,
				 "Speaker route in order, amplifier %s\n",
				 priv->spk_out ? "released" : "held off");
		} else {
			dev_err(card->dev,
				"Speaker stays off: link %d, DSP%d %d, clocks %d\n",
				link, HERO_SPK_DSP + 1, dsp, priv->spk_clocks);
		}
	}

	hero_spk_update(card);

	snd_soc_dapm_mutex_unlock(card);
}

static int hero_spk_feed_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_card *card = w->dapm->card;
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		priv->spk_feed_on = true;
		schedule_work(&priv->spk_work);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		/*
		 * Whatever took the route down, the amplifier goes down in
		 * the same sequence: its only input is the DAI this pin
		 * hangs on.  Disconnect the loudspeaker so that the next
		 * power up starts without it again.
		 */
		priv->spk_feed_on = false;
		priv->spk_ok = false;
		snd_soc_dapm_disable_pin_unlocked(&card->dapm, "SPK");
		break;
	default:
		break;
	}

	return 0;
}

static int hero_spk_switch_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	bool *val = kcontrol->private_value ? &priv->spk_out :
					      &priv->spk_switch;

	ucontrol->value.integer.value[0] = *val;

	return 0;
}

static int hero_spk_switch_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	bool *val = kcontrol->private_value ? &priv->spk_out :
					      &priv->spk_switch;
	bool on = ucontrol->value.integer.value[0];
	bool changed;

	snd_soc_dapm_mutex_lock(card);

	changed = *val != on;
	*val = on;
	if (changed)
		hero_spk_update(card);

	snd_soc_dapm_mutex_unlock(card);

	return changed;
}

/* Taken into DSP5 at the next start of the loudspeaker route */
static int hero_dsm_cal_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	snd_soc_dapm_mutex_lock(card);
	ucontrol->value.integer.value[0] = priv->dsm_cal[mc->reg];
	snd_soc_dapm_mutex_unlock(card);

	return 0;
}

static int hero_dsm_cal_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	long val = ucontrol->value.integer.value[0];
	bool changed;

	if (val < 0 || val > HERO_DSM_VAL_MAX)
		return -EINVAL;

	snd_soc_dapm_mutex_lock(card);
	changed = priv->dsm_cal[mc->reg] != val;
	priv->dsm_cal[mc->reg] = val;
	snd_soc_dapm_mutex_unlock(card);

	return changed;
}

static void hero_spk_stream(struct snd_pcm_substream *substream, bool prepared)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(rtd->card);

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return;

	snd_soc_dapm_mutex_lock(rtd->card);

	if (priv->spk_stream != prepared) {
		priv->spk_stream = prepared;
		hero_spk_update(rtd->card);
	}

	snd_soc_dapm_mutex_unlock(rtd->card);
}

/*
 * From prepare to hw_free a playback stream counts as running for the
 * loudspeaker, the same span in which DAPM treats the stream as active.
 */
static int hero_aif1_prepare(struct snd_pcm_substream *substream)
{
	hero_spk_stream(substream, true);

	return 0;
}

static int hero_aif1_hw_free(struct snd_pcm_substream *substream)
{
	hero_spk_stream(substream, false);

	return 0;
}

static int hero_aif1_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int rate, old_rate = priv->sysclk_rate;
	int ret;

	switch (params_rate(params)) {
	case 8000:
	case 16000:
	case 32000:
	case 48000:
	case 96000:
	case 192000:
		rate = HERO_SYSCLK_48K;
		break;
	case 11025:
	case 22050:
	case 44100:
	case 88200:
	case 176400:
		rate = HERO_SYSCLK_44K1;
		break;
	default:
		dev_err(rtd->card->dev, "Not supported sample rate: %d\n",
			params_rate(params));
		return -EINVAL;
	}

	/* Fails with -EBUSY while the other direction runs in the other family */
	priv->sysclk_rate = rate;
	ret = hero_start_sysclk(rtd->card);
	if (ret < 0) {
		priv->sysclk_rate = old_rate;
		return ret;
	}

	/*
	 * The I2S controller takes both clocks of the link from the codec;
	 * its own operation clock is the bus clock.
	 */
	ret = snd_soc_dai_set_sysclk(cpu_dai, SAMSUNG_I2S_CDCLK, 0,
				     SND_SOC_CLOCK_IN);
	if (ret < 0)
		return ret;

	return snd_soc_dai_set_sysclk(cpu_dai, SAMSUNG_I2S_OPCLK, 0,
				      SAMSUNG_I2S_OPCLK_PCLK);
}

static const struct snd_soc_ops hero_aif1_ops = {
	.hw_params = hero_aif1_hw_params,
	.prepare = hero_aif1_prepare,
	.hw_free = hero_aif1_hw_free,
};

static int hero_set_bias_level(struct snd_soc_card *card,
			       struct snd_soc_dapm_context *dapm,
			       enum snd_soc_bias_level level)
{
	struct snd_soc_pcm_runtime *rtd;

	rtd = snd_soc_get_pcm_runtime(card, &card->dai_link[0]);
	if (!rtd || dapm->dev != snd_soc_rtd_to_codec(rtd, 0)->dev)
		return 0;

	switch (level) {
	case SND_SOC_BIAS_STANDBY:
		/*
		 * The codec leaves OFF without a new hw_params, e.g. when a
		 * stream is started again after a stop: back to the rate of
		 * that stream.  A no-op if hw_params has just done it.
		 */
		if (snd_soc_dapm_get_bias_level(dapm) == SND_SOC_BIAS_OFF) {
			struct hero_audio_priv *priv =
				snd_soc_card_get_drvdata(card);

			hero_start_sysclk(card);
			/* A failure keeps the loudspeaker pin disconnected */
			if (priv->spk_feed)
				hero_start_spk_clocks(card);
		}
		break;
	case SND_SOC_BIAS_OFF:
		hero_stop_spk_clocks(card);
		hero_stop_sysclk(card);
		break;
	default:
		break;
	}

	return 0;
}

static const char * const hero_pins[] = {
	"HP", "RCV", "Main Mic", "Sub Mic", "Headset Mic",
	"SPK", "SPK Feed", "VI SENSING",
};

/*
 * "SPK Feed" keeps the route to the amplifier's DAI running without the
 * amplifier, "VI SENSING" is the source of the sense words the amplifier
 * sends back, as in lucky_arizona.c.
 */
static const struct snd_soc_dapm_route hero_amp_routes[] = {
	{ "SPK Feed", NULL, "DAI_OUT" },
	{ "SPK", NULL, "BE_OUT" },
	{ "HiFi Capture", NULL, "VI SENSING" },
};

static int hero_amp_init(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai *aif4 = snd_soc_rtd_to_cpu(priv->amp_rtd, 0);
	struct snd_soc_dai *amp = snd_soc_rtd_to_codec(priv->amp_rtd, 0);
	int ret;

	ret = snd_soc_dai_set_sysclk(aif4, MADERA_CLK_ASYNCCLK_2, 0, 0);
	if (ret < 0)
		return ret;

	ret = snd_soc_dai_set_sysclk(amp, HERO_AMP_CLK_BCLK, HERO_AMP_SYSCLK,
				     SND_SOC_CLOCK_IN);
	if (ret < 0)
		return ret;

	/*
	 * The codec refuses to move an interface to another sample rate
	 * register while the interface's clock domain is in use, and the
	 * link gets its parameters only when its route is being powered:
	 * select the register now.  The link always runs at 48 kHz, and DSP5
	 * and ASRC2 may be powered before the link writes that.
	 */
	snd_soc_component_update_bits(priv->codec, MADERA_AIF4_RATE_CTRL,
				      MADERA_AIF1_RATE_MASK,
				      HERO_RATE_ASYNC_2 << MADERA_AIF1_RATE_SHIFT);
	snd_soc_component_update_bits(priv->codec, MADERA_ASYNC_SAMPLE_RATE_2,
				      MADERA_ASYNC_SAMPLE_RATE_2_MASK,
				      HERO_SAMPLE_RATE_48K);

	return snd_soc_dapm_add_routes(&card->dapm, hero_amp_routes,
				       ARRAY_SIZE(hero_amp_routes));
}

static int hero_late_probe(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_pcm_runtime *rtd;
	unsigned int i;
	int ret;

	rtd = snd_soc_get_pcm_runtime(card, &card->dai_link[0]);
	priv->codec = snd_soc_rtd_to_codec(rtd, 0)->component;

	if (card->num_links > 1) {
		priv->amp_rtd = snd_soc_get_pcm_runtime(card,
							&card->dai_link[1]);
		ret = hero_amp_init(card);
		if (ret < 0)
			return ret;
	}

	/* Levels only; the enable bits belong to DAPM */
	snd_soc_component_update_bits(priv->codec, MADERA_MIC_BIAS_CTRL_1,
				      HERO_MICB_MASK,
				      HERO_MICB_MV(2800) | HERO_MICB_RATE);
	snd_soc_component_update_bits(priv->codec, MADERA_MIC_BIAS_CTRL_2,
				      HERO_MICB_MASK,
				      HERO_MICB_MV(1800) | HERO_MICB_RATE);

	/*
	 * Nothing is connected until user space says so: a pin that is on
	 * lets a path power up as soon as the mixer settings complete it.
	 */
	for (i = 0; i < ARRAY_SIZE(hero_pins); i++)
		snd_soc_dapm_disable_pin(&card->dapm, hero_pins[i]);

	return snd_soc_dapm_sync(&card->dapm);
}

static const struct snd_kcontrol_new hero_controls[] = {
	SOC_DAPM_PIN_SWITCH("HP"),
	SOC_DAPM_PIN_SWITCH("RCV"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Sub Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
	SOC_DAPM_PIN_SWITCH("VI SENSING"),
	/*
	 * Not pin switches: both only say what user space wants, see
	 * hero_spk_update().  With "SPK Output Switch" off everything up to
	 * the amplifier's DAI runs and the amplifier stays off.
	 */
	SOC_SINGLE_BOOL_EXT("SPK Switch", 0,
			    hero_spk_switch_get, hero_spk_switch_put),
	SOC_SINGLE_BOOL_EXT("SPK Output Switch", 1,
			    hero_spk_switch_get, hero_spk_switch_put),
	/*
	 * Calibration of the loudspeaker for the protection firmware, in
	 * the firmware's own units, see hero_spk_dsm_cal().
	 */
	SOC_SINGLE_EXT("DSM Rdc", HERO_DSM_RDC, 0, HERO_DSM_VAL_MAX, 0,
		       hero_dsm_cal_get, hero_dsm_cal_put),
	SOC_SINGLE_EXT("DSM Temp", HERO_DSM_TEMP, 0, HERO_DSM_VAL_MAX, 0,
		       hero_dsm_cal_get, hero_dsm_cal_put),
};

static const struct snd_soc_dapm_widget hero_dapm_widgets[] = {
	SND_SOC_DAPM_HP("HP", NULL),
	/* the earpiece (receiver) */
	SND_SOC_DAPM_SPK("RCV", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_SPK("SPK", NULL),
	SND_SOC_DAPM_SPK("SPK Feed", hero_spk_feed_event),
	SND_SOC_DAPM_MIC("VI SENSING", NULL),
};

/*
 * As in lucky_arizona.c, with the pin names of the mainline codec driver:
 * the main microphone is a digital one on the IN1AR pins, the second one a
 * digital one on DMIC3, the headset microphone an analogue one on IN2BL.
 */
static const struct snd_soc_dapm_route hero_dapm_routes[] = {
	{ "HP", NULL, "HPOUT1L" },
	{ "HP", NULL, "HPOUT1R" },

	{ "RCV", NULL, "HPOUT3L" },
	{ "RCV", NULL, "HPOUT3R" },

	{ "Main Mic", NULL, "MICBIAS2A" },
	{ "IN1ARN", NULL, "Main Mic" },
	{ "IN1ARP", NULL, "Main Mic" },

	{ "Headset Mic", NULL, "MICBIAS1A" },
	{ "IN2BLN", NULL, "Headset Mic" },
	{ "IN2BLP", NULL, "Headset Mic" },

	{ "Sub Mic", NULL, "MICBIAS2B" },
	{ "DMICCLK3", NULL, "Sub Mic" },
	{ "DMICDAT3", NULL, "Sub Mic" },
};

SND_SOC_DAILINK_DEFS(aif1,
	DAILINK_COMP_ARRAY(COMP_CPU(SAMSUNG_I2S_DAI)),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "cs47l90-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEF(amp_cpus,
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "cs47l90-aif4")));
SND_SOC_DAILINK_DEF(amp_codecs,
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "max98925-aif1")));

/* 32 bit clocks a frame, as Samsung's driver sets the amplifier up for */
static const struct snd_soc_pcm_stream hero_amp_params = {
	.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	.rate_min	= 48000,
	.rate_max	= 48000,
	.channels_min	= 2,
	.channels_max	= 2,
};

static struct snd_soc_dai_link hero_dai_links[] = {
	{
		.name		= "CS47L91 AIF1",
		.stream_name	= "HiFi",
		.ops		= &hero_aif1_ops,
		.dai_fmt	= SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				  SND_SOC_DAIFMT_CBP_CFP,
		SND_SOC_DAILINK_REG(aif1),
	}, {
		/* AIF4 of the codec provides the clocks */
		.name		= "CS47L91 AIF4",
		.stream_name	= "Speaker",
		.dai_fmt	= SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				  SND_SOC_DAIFMT_CBC_CFC,
		.c2c_params	= &hero_amp_params,
		.num_c2c_params	= 1,
		SND_SOC_DAILINK_REG(amp_cpus, amp_codecs),
	},
};

static struct snd_soc_card hero_card = {
	.owner			= THIS_MODULE,

	.dai_link		= hero_dai_links,
	.controls		= hero_controls,
	.num_controls		= ARRAY_SIZE(hero_controls),
	.dapm_widgets		= hero_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(hero_dapm_widgets),
	.dapm_routes		= hero_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(hero_dapm_routes),
	.fully_routed		= true,

	.late_probe		= hero_late_probe,
	.set_bias_level		= hero_set_bias_level,
};

static int hero_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_card *card = &hero_card;
	struct snd_soc_dai_link *link = &hero_dai_links[0];
	struct device_node *cpu_node, *codec_node, *amp_node;
	struct hero_audio_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->card = card;
	ret = devm_work_autocancel(dev, &priv->spk_work, hero_spk_work);
	if (ret)
		return ret;

	snd_soc_card_set_drvdata(card, priv);
	card->dev = dev;

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret < 0)
		return dev_err_probe(dev, ret, "Card name is not specified\n");

	cpu_node = of_parse_phandle(dev->of_node, "i2s-controller", 0);
	codec_node = of_parse_phandle(dev->of_node, "audio-codec", 0);
	amp_node = of_parse_phandle(dev->of_node, "audio-amplifier", 0);
	if (!cpu_node || !codec_node) {
		ret = dev_err_probe(dev, -EINVAL,
				    "i2s-controller or audio-codec missing\n");
		goto out;
	}

	link->cpus->of_node = cpu_node;
	link->platforms->of_node = cpu_node;
	link->codecs->of_node = codec_node;

	/* Without an amplifier the card is as it was: no loudspeaker */
	if (amp_node) {
		hero_dai_links[1].cpus->of_node = codec_node;
		hero_dai_links[1].codecs->of_node = amp_node;
		card->num_links = ARRAY_SIZE(hero_dai_links);
	} else {
		card->num_links = 1;
	}

	ret = devm_snd_soc_register_card(dev, card);
	if (ret < 0)
		dev_err_probe(dev, ret, "Failed to register card\n");

out:
	of_node_put(amp_node);
	of_node_put(codec_node);
	of_node_put(cpu_node);

	return ret;
}

static const struct of_device_id hero_audio_of_match[] = {
	{ .compatible = "hero2,cs47l91-audio" },
	{ },
};
MODULE_DEVICE_TABLE(of, hero_audio_of_match);

/* Nothing, the amplifier least of all, stays powered into a restart */
static void hero_audio_shutdown(struct platform_device *pdev)
{
	snd_soc_poweroff(&pdev->dev);
}

static struct platform_driver hero_audio_driver = {
	.driver = {
		.name		= "hero-cs47l91-audio",
		.pm		= &snd_soc_pm_ops,
		.of_match_table	= hero_audio_of_match,
	},
	.probe	= hero_audio_probe,
	.shutdown = hero_audio_shutdown,
};
module_platform_driver(hero_audio_driver);

MODULE_DESCRIPTION("ASoC: CS47L91 on the Samsung Galaxy S7 (Exynos 8890)");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("FW_CS_DSP");
