// SPDX-License-Identifier: GPL-2.0
/*
 * sm8750 ASoC machine driver (AudioReach / q6apm based)
 *
 * Stage 1: a single APM <-> dummy-codec link so that the card enumerates and
 * the q6apm front-end can be exercised before the real codecs (WCD939x for
 * the headset, AW882xx for the four speakers) are wired up.
 */
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <dt-bindings/sound/qcom,q6dsp-lpass-ports.h>
#include <sound/soc-dapm.h>
#include <sound/pcm_params.h>

#include "common.h"
#include "qdsp6/q6prm.h"
#include "sdw.h"

/*
 * The q6apm-dai component registers no DAIs of its own (it is a DPCM
 * front-end: only the platform side carries the PCM callbacks), so the CPU
 * and codec sides use the dummy DAI and the real work goes through the
 * platform component referenced by OF node.
 */
static const struct snd_soc_component_driver sm8750_fe_component = {
	.name = "sm8750-apm",
};

/*
 * Front-end DAI: its .id is used by q6apm-dai as the AudioReach graph id
 * (the topology SectionGraph index).  With the dummy DAI this is 0 and the
 * graph lookup fails with -ENODEV.
 */
static struct snd_soc_dai_driver sm8750_fe_dai[] = {
	{
		.name = "sm8750-apm-fe",
		/*
		 * DAI id is the AudioReach graph id (tplg's AR_TKN_DAI_INDEX,
		 * fed from PCM_DAI_ID); the PCM device number is link->id.
		 */
		.id = 0,
		.playback = {
			.stream_name = "APM Playback",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S32_LE | SNDRV_PCM_FMTBIT_S24_LE,
			.rate_min = 48000,
			.rate_max = 48000,
			/* Four TDM slots: always open the PCM as 4 channels so
			 * PipeWire mixes stereo sources onto all four speakers. */
			.channels_min = 4,
			.channels_max = 4,
		},
		.capture = {
			.stream_name = "APM Capture",
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S32_LE | SNDRV_PCM_FMTBIT_S24_LE,
			.rate_min = 48000,
			.rate_max = 48000,
			.channels_min = 1,
			.channels_max = 4,
		},
	},
};

SND_SOC_DAILINK_DEFS(apm_playback,
		     DAILINK_COMP_ARRAY(COMP_CPU("sm8750-apm-fe")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_PLATFORM("q6apm-dai")));

/*
 * The four AW882xx smart PAs hang off the secondary TDM (TDM1) of the LPASS,
 * two per serial-data line: sound-channel gives each amp its slot
 * (@34 -> 1, @35 -> 0, @36 -> 2, @37 -> 3, per the stock firmware DT).
 */
SND_SOC_DAILINK_DEFS(tdm_be,
		     DAILINK_COMP_ARRAY(COMP_CPU("SECONDARY_TDM_RX_0")),
		     DAILINK_COMP_ARRAY(COMP_CODEC("aw88261.2-0034", "aw882xx-aif"),
					COMP_CODEC("aw88261.2-0035", "aw882xx-aif"),
					COMP_CODEC("aw88261.2-0036", "aw882xx-aif"),
					COMP_CODEC("aw88261.2-0037", "aw882xx-aif")),
		     DAILINK_COMP_ARRAY(COMP_PLATFORM("q6apm-lpass-dais")));

/*
 * The two microphones are DMIC, clocked by the VA macro and read through the
 * LPASS codec DMA (VA_CODEC_DMA_TX_0).  The topology owns the capture graph;
 * this link only has to bind the DSP backend to the macro so the macro is
 * clocked and its DMIC inputs are powered.
 */
/*
 * The built-in microphones are the analog AMIC inputs of the WCD939x: the
 * codec digitises them and sends them over the LPASS TX SoundWire master into
 * the TX macro's SMIC inputs, so the capture backend is the TX codec DMA and
 * the link needs the codec, the SoundWire master and the macro as codecs.
 */
SND_SOC_DAILINK_DEFS(wcd_capture,
		     DAILINK_COMP_ARRAY(COMP_CPU("TX_CODEC_DMA_TX_3")),
		     DAILINK_COMP_ARRAY(COMP_CODEC("audio-codec", "wcd939x-sdw-tx"),
					COMP_CODEC("soundwire@7630000", "SDW Pin0"),
					COMP_CODEC("6ae0000.codec", "tx_macro_tx1")),
		     DAILINK_COMP_ARRAY(COMP_PLATFORM("q6apm-lpass-dais")));

SND_SOC_DAILINK_DEFS(wcd_playback,
		     DAILINK_COMP_ARRAY(COMP_CPU("RX_CODEC_DMA_RX_0")),
		     DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "wcd939x-sdw-rx"),
					COMP_CODEC(NULL, "SDW Pin0"),
					COMP_CODEC(NULL, "rx_macro_rx1")),
		     DAILINK_COMP_ARRAY(COMP_PLATFORM(NULL)));

struct sm8750_headphone {
	struct snd_soc_jack jack;
	struct notifier_block notifier;
	struct work_struct recover_work;
	struct snd_soc_pcm_runtime *rtd;
	atomic_t needs_reprepare;
	bool plugged;
};

static void sm8750_headphone_recover(struct work_struct *work)
{
	struct sm8750_headphone *headphone =
		container_of(work, struct sm8750_headphone, recover_work);
	struct snd_soc_pcm_runtime *be = headphone->rtd;
	struct snd_soc_dpcm *dpcm;

	/* The jack notifier runs before the analog DAPM path has been synced. */
	mutex_lock(&headphone->jack.mutex);
	mutex_unlock(&headphone->jack.mutex);

	snd_soc_dpcm_mutex_lock(be);
	if (!READ_ONCE(headphone->plugged) ||
	    !atomic_read(&headphone->needs_reprepare))
		goto out_unlock;

	for_each_dpcm_fe(be, SNDRV_PCM_STREAM_PLAYBACK, dpcm) {
		struct snd_pcm_substream *substream;

		substream = snd_soc_dpcm_get_substream(dpcm->fe, SNDRV_PCM_STREAM_PLAYBACK);
		if (substream)
			snd_pcm_stop_xrun(substream);
	}

out_unlock:
	snd_soc_dpcm_mutex_unlock(be);
}

static int sm8750_headphone_jack_event(struct notifier_block *notifier,
				      unsigned long status, void *unused)
{
	struct sm8750_headphone *headphone =
		container_of(notifier, struct sm8750_headphone, notifier);
	bool plugged = status & SND_JACK_HEADPHONE;

	if (headphone->plugged && !plugged) {
		atomic_set(&headphone->needs_reprepare, 1);
	} else if (!headphone->plugged && plugged) {
		atomic_set(&headphone->needs_reprepare, 1);
		schedule_work(&headphone->recover_work);
	}
	WRITE_ONCE(headphone->plugged, plugged);

	return NOTIFY_OK;
}

static int sm8750_headphone_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8750_headphone *headphone;
	bool jack_setup = false;
	int ret;

	headphone = devm_kzalloc(rtd->card->dev, sizeof(*headphone), GFP_KERNEL);
	if (!headphone)
		return -ENOMEM;

	ret = qcom_snd_headset_jack_setup(rtd, &headphone->jack, &jack_setup);
	if (ret)
		return ret;

	headphone->rtd = rtd;
	headphone->notifier.notifier_call = sm8750_headphone_jack_event;
	INIT_WORK(&headphone->recover_work, sm8750_headphone_recover);
	snd_soc_card_set_drvdata(rtd->card, headphone);

	mutex_lock(&headphone->jack.mutex);
	headphone->plugged = headphone->jack.status & SND_JACK_HEADPHONE;
	snd_soc_jack_notifier_register(&headphone->jack, &headphone->notifier);
	mutex_unlock(&headphone->jack.mutex);

	return 0;
}

static void sm8750_headphone_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8750_headphone *headphone = snd_soc_card_get_drvdata(rtd->card);

	snd_soc_jack_notifier_unregister(&headphone->jack, &headphone->notifier);
	cancel_work_sync(&headphone->recover_work);
	qcom_snd_headset_jack_cleanup(rtd);
}

SND_SOC_DAILINK_DEFS(dp_playback,
			     DAILINK_COMP_ARRAY(COMP_CPU("DISPLAY_PORT_RX_0")),
			     DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "i2s-hifi")),
			     DAILINK_COMP_ARRAY(COMP_PLATFORM(NULL)));

static int sm8750_dp_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_jack *jack;
	int ret;

	jack = devm_kzalloc(rtd->card->dev, sizeof(*jack), GFP_KERNEL);
	if (!jack)
		return -ENOMEM;

	ret = qcom_snd_dp_jack_setup(rtd, jack, 0);
	if (ret)
		return ret;

	return snd_soc_component_set_jack(cpu->component, jack, rtd);
}

static void sm8750_dp_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);

	snd_soc_component_set_jack(cpu->component, NULL, NULL);
}

/*
 * Vendor resources put the speakers on a 4-slot TDM frame; each amp receives
 * exactly one slot.  Configure both the LPASS side (when the DAI exposes the
 * op) and the codec side from the same numbers.
 */
static bool tdm_vote_clk = true;
module_param(tdm_vote_clk, bool, 0644);
MODULE_PARM_DESC(tdm_vote_clk, "vote the TDM bit clock through PRM");

static uint tdm_bclk_scale = 1;
module_param(tdm_bclk_scale, uint, 0644);
MODULE_PARM_DESC(tdm_bclk_scale, "multiplier applied to the voted TDM bit clock");

/* Stock DTB: qcom,tdm-max-slots = <4>; 4 amps on 2 data lines, 32-bit slots. */
#define SM8750_TDM_SLOTS	4
#define SM8750_TDM_SLOT_WIDTH	32

static const unsigned int sm8750_amp_slot[] = { 1, 0, 2, 3 };

static int sm8750_tdm_be_hw_params(struct snd_pcm_substream *substream,
				   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *dai;
	unsigned int bclk;
	int i, ret;

	/*
	 * The smart PAs only consume clocks, so the LPASS side must drive
	 * BCK/WS (BP_FP).  This also makes the DSP TDM endpoint config use
	 * an internal frame-sync/bit-clock source.
	 */
	if (cpu_dai->id == SECONDARY_MI2S_RX) {
		/* Plain I2S on the secondary MI2S: no TDM slot programming. */
		ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_BP_FP |
						       SND_SOC_DAIFMT_I2S |
						       SND_SOC_DAIFMT_IB_NF);
		dev_dbg(cpu_dai->dev, "MI2S set_fmt(I2S): %d\n", ret);
		bclk = params_rate(params) * params_channels(params) *
		       SM8750_TDM_SLOT_WIDTH;
	} else {
		ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_BP_FP |
						       SND_SOC_DAIFMT_DSP_B |
						       SND_SOC_DAIFMT_IB_NF);
		if (ret && ret != -ENOTSUPP)
			dev_dbg(cpu_dai->dev, "cpu set_fmt: %d\n", ret);

		ret = snd_soc_dai_set_tdm_slot(cpu_dai, 0,
					       GENMASK(SM8750_TDM_SLOTS - 1, 0),
					       SM8750_TDM_SLOTS, SM8750_TDM_SLOT_WIDTH);
		if (ret && ret != -ENOTSUPP)
			dev_dbg(cpu_dai->dev, "cpu tdm slot: %d\n", ret);

		bclk = params_rate(params) * SM8750_TDM_SLOTS * SM8750_TDM_SLOT_WIDTH;
	}

	/*
	 * Vote for the LPAIF TDM bit clock through the PRM service.  Nothing
	 * appears on the TDM pins and the DSP refuses to start the backend
	 * sub-graph while this clock is off, so it has to be enabled before
	 * the graph is started.  48 kHz * 4 slots * 32 bit = 6.144 MHz.
	 */
	bclk *= tdm_bclk_scale;
	if (tdm_vote_clk) {
		ret = snd_soc_dai_set_sysclk(cpu_dai, LPAIF_MI2S_BCLK, bclk,
					     SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			dev_err(cpu_dai->dev, "cpu set_sysclk(%u): %d\n", bclk, ret);
		else
			dev_dbg(cpu_dai->dev, "TDM bclk %u Hz\n", bclk);
	} else {
		dev_dbg(cpu_dai->dev, "TDM bclk vote skipped (would be %u Hz)\n", bclk);
	}

	for_each_rtd_codec_dais(rtd, i, dai) {
		unsigned int slot = sm8750_amp_slot[i % ARRAY_SIZE(sm8750_amp_slot)];

		ret = snd_soc_dai_set_fmt(dai, SND_SOC_DAIFMT_DSP_B |
					       SND_SOC_DAIFMT_IB_NF |
					       SND_SOC_DAIFMT_CBC_CFC);
		if (ret) {
			dev_err(dai->dev, "set_fmt failed: %d\n", ret);
			return ret;
		}

		ret = snd_soc_dai_set_tdm_slot(dai, 0, BIT(slot),
					       SM8750_TDM_SLOTS,
					       SM8750_TDM_SLOT_WIDTH);
		if (ret) {
			dev_err(dai->dev, "set_tdm_slot(%u) failed: %d\n", slot, ret);
			return ret;
		}
		dev_dbg(dai->dev, "TDM slot %u of %u\n", slot, SM8750_TDM_SLOTS);
	}

	return 0;
}

static const struct snd_soc_ops sm8750_be_ops = {
	.hw_params = sm8750_tdm_be_hw_params,
};

/*
 * The wire side of the TDM link is always 48 kHz / 4 x 32-bit slots, the way
 * stock Android runs TDM-LPAIF-RX-SECONDARY and the way the four amplifiers
 * expect it.  The front end may be 16-bit stereo (it is an ordinary ALSA
 * stream); the AudioReach PCM converter and MFC in the topology do the
 * conversion, so the DSP endpoint must not inherit the front-end format.
 */
static int sm8750_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = rate->max = 48000;
	/* Wire format: 4 slots x 32 bit (stock qcom,tdm-max-slots = <4>). */
	channels->min = channels->max = 4;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);

	return 0;
}

/*
 * Indexed by the CPU DAI id of the backend, which is a port number (for
 * example TX_CODEC_DMA_TX_3 is 120), so the table has to cover the whole
 * id space rather than the number of links.
 */
#define SM8750_MAX_DAI_ID 256

static bool sm8750_stream_prepared[SM8750_MAX_DAI_ID];

static int sm8750_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	if (cpu_dai->id == RX_CODEC_DMA_RX_0) {
		struct sm8750_headphone *headphone = snd_soc_card_get_drvdata(rtd->card);
		struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(rtd->card);

		if (READ_ONCE(headphone->plugged) &&
		    atomic_xchg(&headphone->needs_reprepare, 0) &&
		    sm8750_stream_prepared[cpu_dai->id]) {
			snd_soc_dapm_disable_pin(dapm, "Headphone Jack");
			snd_soc_dapm_sync(dapm);

			qcom_snd_sdw_hw_free(substream,
					     &sm8750_stream_prepared[cpu_dai->id]);
			ret = qcom_snd_sdw_prepare(substream,
						   &sm8750_stream_prepared[cpu_dai->id]);

			mutex_lock(&headphone->jack.mutex);
			if (headphone->plugged)
				snd_soc_dapm_enable_pin(dapm, "Headphone Jack");
			mutex_unlock(&headphone->jack.mutex);
			snd_soc_dapm_sync(dapm);

			dev_dbg(rtd->dev, "SoundWire re-prepare -> %d (prepared %d)\n",
				ret, sm8750_stream_prepared[cpu_dai->id]);
			return ret;
		}
	}

	dev_dbg(rtd->dev, "SoundWire prepare cpu dai %s id %d\n",
		cpu_dai->name, cpu_dai->id);
	ret = qcom_snd_sdw_prepare(substream,
				   &sm8750_stream_prepared[cpu_dai->id]);
	dev_dbg(rtd->dev, "SoundWire prepare -> %d (prepared %d)\n", ret,
		sm8750_stream_prepared[cpu_dai->id]);
	return ret;
}

static int sm8750_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream,
				    &sm8750_stream_prepared[cpu_dai->id]);
}

/*
 * The capture backend is reached through the SoundWire link between the codec
 * and the TX macro, so the SoundWire stream has to be allocated at startup and
 * handed to every codec DAI - without it the codec has no stream runtime when
 * hw_params runs.
 */
/*
 * The codec-DMA (LPAIF RXTX) interface, like the TDM ones, is only clocked
 * once the application processor votes for the interface clock through PRM.
 * Without it the DSP starts the graphs but the codec-DMA backend never fills
 * a period, so every capture read comes back with zero bytes.
 */
static uint codec_dma_clk_hz;
module_param(codec_dma_clk_hz, uint, 0644);
MODULE_PARM_DESC(codec_dma_clk_hz,
		 "codec-DMA interface clock in Hz (0 = rate * channels * 16)");

static int sm8750_codec_dma_hw_params(struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int clk;
	int ret;

	clk = codec_dma_clk_hz;
	if (!clk)
		clk = params_rate(params) * params_channels(params) * 16;

	ret = snd_soc_dai_set_sysclk(cpu_dai, LPAIF_MI2S_BCLK, clk,
				     SND_SOC_CLOCK_IN);
	if (ret && ret != -ENOTSUPP)
		dev_err(cpu_dai->dev, "codec-DMA set_sysclk(%u): %d\n", clk, ret);
	else
		dev_info(cpu_dai->dev, "codec-DMA interface clock %u Hz\n", clk);

	return 0;
}

/*
 * Pin the codec-DMA backend's wire format instead of letting DPCM hand the
 * frontend's rate and format down. The capture topology also specifies the
 * number of active microphone channels, which must reach the codec DMA.
 */
static int sm8750_codec_dma_be_fixup(struct snd_soc_pcm_runtime *rtd,
				   struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
						      SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
							  SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = rate->max = 48000;
	if (snd_soc_rtd_to_cpu(rtd, 0)->id == RX_CODEC_DMA_RX_0)
		channels->min = channels->max = 2;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);

	return 0;
}

static const struct snd_soc_ops sm8750_codec_dma_ops = {
	.startup = qcom_snd_sdw_startup,
	.shutdown = qcom_snd_sdw_shutdown,
	.hw_params = sm8750_codec_dma_hw_params,
	.prepare = sm8750_snd_prepare,
	.hw_free = sm8750_snd_hw_free,
};

static struct snd_soc_dai_link sm8750_dai_links[] = {
	{
		.name = "APM Playback",
		.stream_name = "MultiMedia1 Playback",
		/* tplg's MultiMedia1 Playback owns PCM device 0 */
		.id = 1,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		/*
		 * This link has no DAPM path to the backend (the topology owns the
		 * routing), so it used to expose a second, unusable PCM
		 * (hw:0,1 + a dead capture).  Keep the DAI for the card but do not
		 * create a PCM; hw:0,0 from the topology is the real one.
		 */
		.no_pcm = 1,
		SND_SOC_DAILINK_REG(apm_playback),
	},
	{
		.name = "Secondary TDM0",
		.stream_name = "Secondary TDM0 Playback",
		.no_pcm = 1,
		.ops = &sm8750_be_ops,
		.be_hw_params_fixup = sm8750_be_hw_params_fixup,
		SND_SOC_DAILINK_REG(tdm_be),
	},
	{
		.name = "WCD Capture",
		/*
		 * Must match the capture stream name of the device sub-graph in
		 * the topology ("<DEVICE> Capture"): that widget is what the
		 * topology's capture route connects the stream mixer to, and
		 * DPCM finds backends through exactly that DAPM path.
		 */
		.stream_name = "TX_CODEC_DMA_TX_3 Capture",
		/* pure DPCM backend: the topology's capture PCM drives it */
		.no_pcm = 1,
		.be_hw_params_fixup = sm8750_codec_dma_be_fixup,
		.ops = &sm8750_codec_dma_ops,
		SND_SOC_DAILINK_REG(wcd_capture),
	},
	{
		.name = "WCD Playback",
		.stream_name = "RX_CODEC_DMA_RX_0 Playback",
		.no_pcm = 1,
		.init = sm8750_headphone_init,
		.exit = sm8750_headphone_exit,
		.be_hw_params_fixup = sm8750_codec_dma_be_fixup,
		.ops = &sm8750_codec_dma_ops,
		SND_SOC_DAILINK_REG(wcd_playback),
	},
	{
		.name = "DisplayPort",
		.stream_name = "DISPLAY_PORT_RX_0 Playback",
		.no_pcm = 1,
		.init = sm8750_dp_init,
		.exit = sm8750_dp_exit,
		SND_SOC_DAILINK_REG(dp_playback),
	},
};

/*
 * The q6apm "audio" component is what loads the AudioReach topology
 * (q6apm_audio_probe -> audioreach_tplg_init).  It is not part of any DAI
 * link, so it must be listed as an auxiliary device to get probed.
 */
static struct snd_soc_aux_dev sm8750_aux_devs[] = {
	{
		/* of_node is filled in at probe time (the GPR service node) */
		.dlc = { },
	},
};

/*
 * The AudioReach "virtual mixer" control ties the stream sub-graph to the
 * device sub-graph: its put() installs the module-to-module connection that
 * ends up in the GRAPH_OPEN payload and connects the DAPM path DPCM needs to
 * find the backend.  Nothing in userspace turns it on by default, so every PCM
 * open would fail with "no backend DAIs enabled".
 *
 * The control only exists once the topology has been loaded *and* the control
 * has been registered with the card, which happens after late_probe(), so poll
 * for it from a delayed work instead of racing the card registration.
 */
static const char * const sm8750_mixer_controls[] = {
	/* stream sub-graph -> speaker TDM device sub-graph */
	"SECONDARY_TDM_RX_0 Audio Mixer MultiMedia1",
	/* stream sub-graph -> DMIC capture device sub-graph */
	"MultiMedia3 Mixer TX_CODEC_DMA_TX_3",
};

/*
 * Capture path of the built-in microphones.  They are the analog AMIC1/AMIC4
 * inputs of the WCD939x: the codec digitises them and feeds them into the TX
 * macro's SMIC inputs over SoundWire, so the decimators have to be switched to
 * the SoundWire microphones and their inputs to the codec's ADC ports.
 */
static const char * const sm8750_capture_mixer_controls[] = {
	"ADC1 Switch",
	"ADC3 Switch",
	"ADC1_MIXER Switch",
	"ADC3_MIXER Switch",
	"TX_AIF1_CAP Mixer DEC0",
	"TX_AIF1_CAP Mixer DEC1",
};

static const struct {
	const char *name;
	const char *item;
} sm8750_capture_mux_controls[] = {
	{ "TX0 MODE", "ADC_LP" },
	{ "TX1 MODE", "ADC_LP" },
	{ "ADC1 MUX", "CH1_AMIC1" },
	{ "ADC3 MUX", "CH3_AMIC4" },
	{ "TX DEC0 MUX", "SWR_MIC" },
	{ "TX DEC1 MUX", "SWR_MIC" },
	{ "TX SMIC MUX0", "SWR_MIC4" },
	{ "TX SMIC MUX1", "SWR_MIC6" },
};

static const struct {
	const char *name;
	unsigned int value;
} sm8750_capture_volume_controls[] = {
	{ "ADC1 Volume", 12 },
	{ "ADC3 Volume", 12 },
	/* Decimator gain is 1 dB per step with -84 dB at 0, so 102 is +18 dB:
	 * the vendor's unprocessed capture path uses that value, and it lifts the
	 * microphones' own noise floor to about -50 dBFS with taps near
	 * -11 dBFS, instead of a -66 dBFS floor at 0 dB. */
	{ "TX_DEC0 Volume", 102 },
	{ "TX_DEC1 Volume", 102 },
};
#define SM8750_TDM_MIXER_TRIES 25
#define SM8750_TDM_MIXER_INTERVAL_MS 200

static struct snd_soc_card *sm8750_card_ptr;
static int sm8750_mixer_tries;

static void sm8750_ctl_set_int(struct snd_soc_card *card, const char *name,
			       unsigned int value)
{
	struct snd_ctl_elem_value uctl = { 0 };
	struct snd_kcontrol *kctl = snd_soc_card_get_kcontrol(card, name);

	if (!kctl)
		return;

	uctl.id = kctl->id;
	uctl.value.integer.value[0] = value;

	if (kctl->put(kctl, &uctl) < 0)
		dev_err(card->dev, "failed to set %s = %u\n", name, value);
	else
		dev_dbg(card->dev, "set %s = %u\n", name, value);
}

static void sm8750_mixer_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(sm8750_mixer_work_struct, sm8750_mixer_work);

static void sm8750_ctl_set_bool(struct snd_soc_card *card, const char *name)
{
	struct snd_ctl_elem_value uctl = { 0 };
	struct snd_kcontrol *kctl = snd_soc_card_get_kcontrol(card, name);
	int c;

	if (!kctl)
		return;

	uctl.id = kctl->id;
	for (c = 0; c < 2; c++)
		uctl.value.integer.value[c] = 1;

	if (kctl->put(kctl, &uctl) < 0)
		dev_err(card->dev, "failed to enable %s\n", name);
	else
		dev_dbg(card->dev, "enabled %s\n", name);
}

/* Select an enumerated mixer by item name; the item order is driver-defined. */
static void sm8750_ctl_set_enum(struct snd_soc_card *card, const char *name,
				const char *item)
{
	struct snd_ctl_elem_value uctl = { 0 };
	struct snd_ctl_elem_info info = { 0 };
	struct snd_kcontrol *kctl = snd_soc_card_get_kcontrol(card, name);
	int i;

	if (!kctl)
		return;

	info.id = kctl->id;
	if (kctl->info(kctl, &info) < 0)
		return;
	if (info.type != SNDRV_CTL_ELEM_TYPE_ENUMERATED) {
		dev_err(card->dev, "%s is not an enumerated control\n", name);
		return;
	}

	for (i = 0; i < info.value.enumerated.items; i++) {
		info.value.enumerated.item = i;
		if (kctl->info(kctl, &info) < 0)
			return;
		if (!strcmp(info.value.enumerated.name, item))
			break;
	}
	if (i == info.value.enumerated.items) {
		dev_err(card->dev, "%s has no item %s\n", name, item);
		return;
	}

	uctl.id = kctl->id;
	uctl.value.enumerated.item[0] = i;

	if (kctl->put(kctl, &uctl) < 0)
		dev_err(card->dev, "failed to select %s = %s\n", name, item);
	else
		dev_dbg(card->dev, "selected %s = %s\n", name, item);
}

static void sm8750_mixer_work(struct work_struct *work)
{
	struct snd_soc_card *card = sm8750_card_ptr;
	unsigned int i;

	if (!card)
		return;

	for (i = 0; i < ARRAY_SIZE(sm8750_mixer_controls); i++)
		sm8750_ctl_set_bool(card, sm8750_mixer_controls[i]);

	for (i = 0; i < ARRAY_SIZE(sm8750_capture_mixer_controls); i++)
		sm8750_ctl_set_bool(card, sm8750_capture_mixer_controls[i]);

	for (i = 0; i < ARRAY_SIZE(sm8750_capture_volume_controls); i++)
		sm8750_ctl_set_int(card, sm8750_capture_volume_controls[i].name,
				   sm8750_capture_volume_controls[i].value);

	for (i = 0; i < ARRAY_SIZE(sm8750_capture_mux_controls); i++)
		sm8750_ctl_set_enum(card, sm8750_capture_mux_controls[i].name,
				    sm8750_capture_mux_controls[i].item);

	/*
	 * Components and the topology register their controls at different
	 * points of the card bind, so keep applying the whole set for a while
	 * instead of guessing when the last one showed up.
	 */
	if (++sm8750_mixer_tries < SM8750_TDM_MIXER_TRIES) {
		schedule_delayed_work(&sm8750_mixer_work_struct,
				      msecs_to_jiffies(SM8750_TDM_MIXER_INTERVAL_MS));
		return;
	}

	for (i = 0; i < ARRAY_SIZE(sm8750_capture_mux_controls); i++) {
		if (!snd_soc_card_get_kcontrol(card, sm8750_capture_mux_controls[i].name))
			dev_warn(card->dev, "%s: %s not registered\n", __func__,
				 sm8750_capture_mux_controls[i].name);
	}
}

static int sm8750_late_probe(struct snd_soc_card *card)
{
	unsigned int i;

	sm8750_card_ptr = card;
	sm8750_mixer_tries = 0;

	/*
	 * The VA macro is a plain ASoC component, so its controls exist by the
	 * time the card binds: set the capture path here instead of racing the
	 * topology controls in the delayed work.
	 */
	for (i = 0; i < ARRAY_SIZE(sm8750_capture_mixer_controls); i++)
		sm8750_ctl_set_bool(card, sm8750_capture_mixer_controls[i]);

	for (i = 0; i < ARRAY_SIZE(sm8750_capture_mux_controls); i++)
		sm8750_ctl_set_enum(card, sm8750_capture_mux_controls[i].name,
				    sm8750_capture_mux_controls[i].item);

	schedule_delayed_work(&sm8750_mixer_work_struct,
			      msecs_to_jiffies(SM8750_TDM_MIXER_INTERVAL_MS));
	return 0;
}

/*
 * Capture path of the built-in microphones.  The analog AMIC1/AMIC4 inputs of
 * the WCD939x are biased by its own mic bias supplies, and the codec's ADC
 * outputs feed the TX macro's SoundWire inputs, which the SMIC muxes select
 * (SWR_MIC4 for ADC1, SWR_MIC6 for ADC3).
 *
 * All four codec ADCs leave the WCD939x on its first SoundWire data port, as
 * consecutive channels of that port, which is also what the codec does when
 * its TX channel map is left at the reset value.  The TX macro numbers the
 * SoundWire inputs four per data port starting at the second port, so ADC1
 * (channel 1) is SWR_MIC4 and ADC3 (channel 3) is SWR_MIC6.
 */
static const struct snd_soc_dapm_widget sm8750_widgets[] = {
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_MIC("Mic Jack", NULL),
};

static const struct snd_soc_dapm_route sm8750_audio_routes[] = {
	{ "Headphone Jack", NULL, "HPHL" },
	{ "Headphone Jack", NULL, "HPHR" },
	{ "IN1_HPHL", NULL, "HPHL_OUT" },
	{ "IN2_HPHR", NULL, "HPHR_OUT" },
	{ "AMIC1", NULL, "MIC BIAS1" },
	{ "AMIC2", NULL, "MIC BIAS2" },
	{ "AMIC2", NULL, "Mic Jack" },
	{ "AMIC4", NULL, "MIC BIAS4" },
	{ "TX SWR_INPUT4", NULL, "ADC1_OUTPUT" },
	{ "TX SWR_INPUT5", NULL, "ADC2_OUTPUT" },
	{ "TX SWR_INPUT6", NULL, "ADC3_OUTPUT" },
};

static struct snd_soc_card sm8750_card = {
	.name = "sm8750",
	.owner = THIS_MODULE,
	.dai_link = sm8750_dai_links,
	.num_links = ARRAY_SIZE(sm8750_dai_links),
	.aux_dev = sm8750_aux_devs,
	.num_aux_devs = ARRAY_SIZE(sm8750_aux_devs),
	.late_probe = sm8750_late_probe,
	.dapm_widgets = sm8750_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sm8750_widgets),
	.dapm_routes = sm8750_audio_routes,
	.num_dapm_routes = ARRAY_SIZE(sm8750_audio_routes),
};

static int sm8750_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct device_node *np;
	int ret;

	card = devm_kzalloc(&pdev->dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	*card = sm8750_card;
	card->dev = &pdev->dev;
	card->driver_name = "sm8750";

	/*
	 * The platform side must reference the q6apm DAI component by OF node:
	 * its component name is the device name (e.g. "...service@1:dais"),
	 * not the DAI name.
	 */
	{
		struct device_node *svc =
			of_find_node_by_path("/soc@0/remoteproc@6800000/glink-edge/gpr/service@1");
		if (svc) {
			sm8750_aux_devs[0].dlc.of_node = svc;
			dev_dbg(&pdev->dev, "aux q6apm component %pOF\n", svc);
		} else {
			dev_warn(&pdev->dev, "q6apm service node not found for aux dev\n");
		}
	}

	np = of_find_node_by_path("/soc@0/remoteproc@6800000/glink-edge/gpr/service@1/dais");
	if (np) {
		sm8750_dai_links[0].platforms[0].of_node = np;
		sm8750_dai_links[0].platforms[0].name = NULL;
		dev_dbg(&pdev->dev, "using q6apm platform node %pOF\n", np);
	} else {
		dev_warn(&pdev->dev, "q6apm dais node not found, platform falls back to DAI name\n");
	}

	/*
	 * The four smart PAs are bound by OF node rather than component name:
	 * the Awinic driver's component name is whatever the i2c device is
	 * called, which is not something to hard-code here.
	 */
	{
		/*
		 * The vendor driver names its DAI "aw882xx-aif-<sound-channel>"
		 * (aw882xx_append_channel_suffix), not "<bus>-<addr>".  The
		 * sound-channel values are 1/0/2/3 for @34..@37.
		 */
		static const char * const amp_dai_names[] = {
			"aw882xx-aif-1", "aw882xx-aif-0",
			"aw882xx-aif-2", "aw882xx-aif-3",
		};
		static const char * const amp_paths[] = {
			"/soc@0/geniqup@ac0000/i2c@a94000/aw882xx_smartpa@34",
			"/soc@0/geniqup@ac0000/i2c@a94000/aw882xx_smartpa@35",
			"/soc@0/geniqup@ac0000/i2c@a94000/aw882xx_smartpa@36",
			"/soc@0/geniqup@ac0000/i2c@a94000/aw882xx_smartpa@37",
		};
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(amp_paths); i++) {
			struct device_node *amp = of_find_node_by_path(amp_paths[i]);

			if (!amp) {
				dev_warn(&pdev->dev, "amp node %s not found\n",
					 amp_paths[i]);
				continue;
			}
			sm8750_dai_links[1].codecs[i].of_node = amp;
			sm8750_dai_links[1].codecs[i].name = NULL;
			sm8750_dai_links[1].codecs[i].dai_name = amp_dai_names[i];
		}
	}

	/* BE platform: the lpass-dais component, also matched by OF node */
	if (ARRAY_SIZE(sm8750_dai_links) > 1) {
		np = of_find_node_by_path("/soc@0/remoteproc@6800000/glink-edge/gpr/service@1/bedais");
		if (np) {
			sm8750_dai_links[1].platforms[0].of_node = np;
			sm8750_dai_links[1].platforms[0].name = NULL;
			dev_dbg(&pdev->dev, "using q6apm bedais node %pOF\n", np);
		} else {
			dev_warn(&pdev->dev, "q6apm bedais node not found\n");
		}
	}

	/*
	 * The capture backend uses the same LPASS DAI component, and all three
	 * codecs have to be matched by OF node because their components are
	 * named after the platform device rather than after the DT node.
	 */
	{
		static const struct {
			const char *path;
			const char *dai;
		} capture_codecs[] = {
			{ "/audio-codec", "wcd939x-sdw-tx" },
			{ "/soc@0/soundwire@7630000", "SDW Pin0" },
			{ "/soc@0/codec@6ae0000", "tx_macro_tx1" },
		};
		unsigned int i, c;

		for (i = 0; i < ARRAY_SIZE(sm8750_dai_links); i++) {
			struct snd_soc_dai_link *link = &sm8750_dai_links[i];

			if (strcmp(link->name, "WCD Capture"))
				continue;

			np = of_find_node_by_path("/soc@0/remoteproc@6800000/glink-edge/gpr/service@1/bedais");
			if (np) {
				link->platforms[0].of_node = np;
				link->platforms[0].name = NULL;
			} else {
				dev_warn(&pdev->dev, "LPASS bedais node not found\n");
			}

			for (c = 0; c < ARRAY_SIZE(capture_codecs); c++) {
				np = of_find_node_by_path(capture_codecs[c].path);
				if (!np) {
					dev_warn(&pdev->dev, "%s not found\n",
						 capture_codecs[c].path);
					continue;
				}
				link->codecs[c].of_node = np;
				link->codecs[c].name = NULL;
				link->codecs[c].dai_name = capture_codecs[c].dai;
			}
		}
	}

	/* The headphone backend uses the RX SoundWire master and RX macro. */
	wcd_playback_platforms[0].of_node = sm8750_dai_links[1].platforms[0].of_node;
	wcd_playback_codecs[0].of_node = wcd_capture_codecs[0].of_node;
	wcd_playback_codecs[1].of_node = of_find_node_by_path("/soc@0/soundwire@6ad0000");
	wcd_playback_codecs[2].of_node = of_find_node_by_path("/soc@0/codec@6ac0000");

	/* The DRM bridge's codec is matched against its DP controller node. */
	dp_playback_codecs[0].of_node = of_find_node_by_path(
		"/soc@0/display-subsystem@ae00000/displayport-controller@af54000");
	if (!dp_playback_codecs[0].of_node)
		card->num_links--;
	else
		dp_playback_platforms[0].of_node = sm8750_dai_links[1].platforms[0].of_node;

	ret = devm_snd_soc_register_component(&pdev->dev, &sm8750_fe_component,
					      sm8750_fe_dai,
					      ARRAY_SIZE(sm8750_fe_dai));
	if (ret) {
		dev_err(&pdev->dev, "FE component register failed %d\n", ret);
		return ret;
	}

	dev_dbg(&pdev->dev, "registering sm8750 card\n");
	ret = devm_snd_soc_register_card(&pdev->dev, card);
	dev_dbg(&pdev->dev, "card register returned %d\n", ret);
	return ret;
}

static const struct of_device_id snd_sm8750_dt_match[] = {
	{ .compatible = "qcom,sm8750-sndcard" },
	{}
};
MODULE_DEVICE_TABLE(of, snd_sm8750_dt_match);

static struct platform_driver snd_sm8750_driver = {
	.probe = sm8750_platform_probe,
	.driver = {
		.name = "snd-sm8750",
		.of_match_table = snd_sm8750_dt_match,
	},
};
module_platform_driver(snd_sm8750_driver);

MODULE_AUTHOR("zhiyu port");
MODULE_DESCRIPTION("Qualcomm SM8750 ASoC machine driver");
MODULE_LICENSE("GPL");
