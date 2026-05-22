#pragma once

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @defgroup g03_audio Audio
 *  @brief Audio BSP API — ES8311 codec over I2S0 with PA on GPIO11
 *  @{
 */

/* I2S GPIO pins (board-fixed, not menuconfig-configurable) */
#define BSP_I2S_SCLK        (GPIO_NUM_12)
#define BSP_I2S_MCLK        (GPIO_NUM_13)
#define BSP_I2S_LCLK        (GPIO_NUM_10)
#define BSP_I2S_DOUT        (GPIO_NUM_9)
#define BSP_I2S_DSIN        (GPIO_NUM_48)
#define BSP_POWER_AMP_IO    (GPIO_NUM_11)

/** Default sample rate used by bsp_audio_init() when no config is supplied */
#define BSP_AUDIO_SAMPLE_RATE   (16000)

/** Initialiser for the i2s_std_gpio_cfg_t sub-struct using board pin assignments */
#define BSP_I2S_GPIO_CFG \
    { \
        .mclk = BSP_I2S_MCLK, \
        .bclk = BSP_I2S_SCLK, \
        .ws   = BSP_I2S_LCLK, \
        .dout = BSP_I2S_DOUT, \
        .din  = BSP_I2S_DSIN, \
        .invert_flags = {}, \
    }

/** Full-duplex mono i2s_std_config_t at the given sample rate */
#define BSP_I2S_DUPLEX_MONO_CFG(_sample_rate) \
    { \
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(_sample_rate), \
        .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO), \
        .gpio_cfg = BSP_I2S_GPIO_CFG, \
    }

/** @} */ // end of g03_audio

/**
 * @brief Initialize the I2S peripheral for audio playback and capture
 *
 * Opens I2S0 as master in standard mode, creating both a TX channel
 * (speaker) and an RX channel (microphone) from a single channel pair.
 * If @p i2s_config is NULL the board default is used: BSP_AUDIO_SAMPLE_RATE Hz,
 * 16-bit mono, MSB slot format.
 *
 * After a successful call the shared codec data interface is ready and the
 * codec-init functions below can be called.  Calling this function again when
 * already initialized is a no-op.
 *
 * @note bsp_i2c_init() is called automatically by bsp_audio_codec_speaker_init()
 *       and bsp_audio_codec_microphone_init() if not already done.
 *
 * @param[in] i2s_config  Custom I2S config, or NULL for the board default.
 *
 * @return
 *      - ESP_OK                On success or already initialized
 *      - ESP_ERR_INVALID_ARG   Bad I2S parameter
 *      - ESP_FAIL              Channel or data-interface allocation failure
 */
esp_err_t bsp_audio_init(const i2s_std_config_t *i2s_config);

/**
 * @brief Create a codec device handle for speaker output
 *
 * Lazily calls bsp_i2c_init() and bsp_audio_init() if needed, then
 * returns an esp_codec_dev handle bound to the I2S TX channel and the
 * on-board ES8311 codec.
 *
 * The caller must open the device at the desired sample rate and set the
 * output volume before writing audio:
 * @code
 *     esp_codec_dev_handle_t spk = bsp_audio_codec_speaker_init();
 *     esp_codec_dev_sample_info_t fs = { .bits_per_sample = 16,
 *                                        .channel = 2,
 *                                        .sample_rate = 16000 };
 *     esp_codec_dev_open(spk, &fs);
 *     esp_codec_dev_set_out_vol(spk, 80);
 *     esp_codec_dev_write(spk, pcm_buf, buf_len);
 * @endcode
 *
 * @return Valid esp_codec_dev_handle_t on success, NULL on failure.
 */
esp_codec_dev_handle_t bsp_audio_codec_speaker_init(void);

/**
 * @brief Create a codec device handle for microphone input
 *
 * Lazily calls bsp_i2c_init() and bsp_audio_init() if needed, then
 * returns an esp_codec_dev handle bound to the I2S RX channel and the
 * on-board ES8311 codec.
 *
 * The caller must open the device at the desired sample rate before reading:
 * @code
 *     esp_codec_dev_handle_t mic = bsp_audio_codec_microphone_init();
 *     esp_codec_dev_sample_info_t fs = { .bits_per_sample = 16,
 *                                        .channel = 1,
 *                                        .sample_rate = 16000 };
 *     esp_codec_dev_open(mic, &fs);
 *     esp_codec_dev_read(mic, pcm_buf, buf_len);
 * @endcode
 *
 * @return Valid esp_codec_dev_handle_t on success, NULL on failure.
 */
esp_codec_dev_handle_t bsp_audio_codec_microphone_init(void);

#ifdef __cplusplus
}
#endif
