/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_H
#define _Q6_VOICE_H

enum q6voice_path_type {
	Q6VOICE_PATH_VOICE		= 0,
	Q6VOICE_PATH_VOIP		= 1,
	Q6VOICE_PATH_VOLTE		= 2,
	Q6VOICE_PATH_VOICE2		= 3,
	Q6VOICE_PATH_QCHAT		= 4,
	Q6VOICE_PATH_VOWLAN		= 5,
	Q6VOICE_PATH_VOICEMMODE1	= 6,
	Q6VOICE_PATH_VOICEMMODE2	= 7,
	Q6VOICE_PATH_COUNT
};

/* What the voice processing is tuned for */
enum q6voice_setting {
	Q6VOICE_OUTPUT,
	Q6VOICE_MICROPHONES,
	Q6VOICE_BAND,
	Q6VOICE_NUM_SETTINGS
};

enum q6voice_output {
	Q6VOICE_OUTPUT_NONE,
	Q6VOICE_OUTPUT_EARPIECE,
	Q6VOICE_OUTPUT_SPEAKER,
	Q6VOICE_OUTPUT_HEADPHONES,
	Q6VOICE_OUTPUT_HEADSET,
	Q6VOICE_OUTPUT_BLUETOOTH,
};

enum q6voice_microphones {
	Q6VOICE_MICROPHONES_ONE,
	Q6VOICE_MICROPHONES_TWO,
};

enum q6voice_band {
	Q6VOICE_BAND_NARROW,
	Q6VOICE_BAND_WIDE,
};

struct q6voice;

/**
 * typedef q6voice_port_format_fn - get the format an AFE port runs with
 * @priv: pointer given to q6voice_set_port_format_fn()
 * @port: AFE port (DAI ID of q6afe)
 * @rate: set to the sample rate
 * @channels: set to the number of channels
 *
 * Return: 0 on success, a negative error code otherwise.
 */
typedef int (*q6voice_port_format_fn)(void *priv, int port, unsigned int *rate,
				      unsigned int *channels);

struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_3,
			       const char *cal_path);
void q6voice_set_port_format_fn(struct q6voice *v, q6voice_port_format_fn fn,
				void *priv);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture);
bool q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index);
int q6voice_resume(struct q6voice *v, enum q6voice_path_type path);

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path,
			 bool capture);
void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path,
			  bool capture, u32 topo);

bool q6voice_has_calibration(struct q6voice *v);
unsigned int q6voice_get_setting(struct q6voice *v,
				 enum q6voice_setting setting);
bool q6voice_change_setting(struct q6voice *v, enum q6voice_setting setting,
			    unsigned int value);
bool q6voice_get_call_active(struct q6voice *v);
bool q6voice_set_call_active(struct q6voice *v, bool active);

bool q6voice_get_tx_mute(struct q6voice *v);
int q6voice_set_tx_mute(struct q6voice *v, bool mute);

#endif /* _Q6_VOICE_H */
