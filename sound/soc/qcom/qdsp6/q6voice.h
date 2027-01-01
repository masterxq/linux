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
 * struct q6voice_port_ops - what the voice paths need to know of the AFE ports
 * @get_format: get the format an AFE port (DAI ID of q6afe) runs with, return 0
 *	or a negative error code; called whenever a calibrated path starts
 * @start: start the ports of a path whose front end runs if they do not run,
 *	return whether they run then; called without locks
 */
struct q6voice_port_ops {
	int (*get_format)(void *priv, int port, unsigned int *rate,
			  unsigned int *channels);
	bool (*start)(void *priv, enum q6voice_path_type path);
};

struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_3,
			       const char *cal_path);
void q6voice_set_port_ops(struct q6voice *v, const struct q6voice_port_ops *ops,
			  void *priv);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture);
bool q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index);
int q6voice_resume(struct q6voice *v, enum q6voice_path_type path,
		   bool ports_run);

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
