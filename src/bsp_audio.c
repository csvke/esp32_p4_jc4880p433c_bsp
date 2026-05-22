/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file bsp_audio.c
 * @brief Audio hardware abstraction for JC4880P433C board
 *
 * This module initializes the ES8311 audio codec via I2C and drives it
 * over I2S0 in full-duplex standard mode.  The I2S peripheral is shared
 * between the speaker (TX) and microphone (RX) codec devices; both are
 * configured from the same channel pair opened by bsp_audio_init().
 *
 * Hardware:
 * - Codec: ES8311 (I2C address 0x18, controlled via shared I2C bus)
 * - I2S:   I2S0, master role, MSB slot format
 * - MCLK:  GPIO13   BCLK: GPIO12   LRCLK: GPIO10
 * - DOUT:  GPIO9 (speaker)   DIN: GPIO48 (microphone)
 * - PA enable: GPIO11 (active high, driven by esp_codec_dev framework)
 */

#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev_defaults.h"
#include "es8311_codec.h"
#include "esp_codec_dev.h"
#include "bsp/esp-bsp.h"

static const char *TAG = "BSP_AUDIO";

static i2s_chan_handle_t            s_i2s_tx      = NULL;
static i2s_chan_handle_t            s_i2s_rx      = NULL;
static const audio_codec_data_if_t *s_i2s_data_if = NULL;

/**
 * @brief Initialize the I2S peripheral for audio playback and capture
 *
 * Opens I2S0 as master in standard mode, creating both a TX channel
 * (speaker output) and an RX channel (microphone input) from a single
 * channel pair.  If @p i2s_config is NULL the board default is used:
 * BSP_AUDIO_SAMPLE_RATE Hz, 16-bit, mono, MSB slot format.
 *
 * After this call succeeds the shared codec data interface is ready and
 * bsp_audio_codec_speaker_init() / bsp_audio_codec_microphone_init()
 * can be called.  Calling this function again when already initialized
 * is a no-op.
 *
 * @note  bsp_i2c_init() must be called before this function if the codec
 *        functions do not already trigger it via their lazy-init path.
 *
 * @param[in] i2s_config  Custom I2S standard-mode config, or NULL to use
 *                        the board default (BSP_I2S_DUPLEX_MONO_CFG).
 *
 * @return
 *      - ESP_OK                On success or already initialized
 *      - ESP_ERR_INVALID_ARG   Bad I2S parameter
 *      - ESP_FAIL              I2S channel or codec data interface error
 */
esp_err_t bsp_audio_init(const i2s_std_config_t *i2s_config)
{
    if (s_i2s_tx != NULL) {
        return ESP_OK;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear_after_cb = true;
    chan_cfg.dma_frame_num = 256; // pre-aligned: 256 frames × 2 bytes = 512-byte DMA buffers
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, &s_i2s_tx, &s_i2s_rx), TAG, "i2s_new_channel failed");

    const i2s_std_config_t default_cfg = BSP_I2S_DUPLEX_MONO_CFG(BSP_AUDIO_SAMPLE_RATE);
    const i2s_std_config_t *p_cfg = (i2s_config != NULL) ? i2s_config : &default_cfg;

    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_tx, p_cfg), TAG, "i2s TX init failed");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_tx),               TAG, "i2s TX enable failed");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_i2s_rx, p_cfg), TAG, "i2s RX init failed");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_i2s_rx),               TAG, "i2s RX enable failed");

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port      = I2S_NUM_0,
        .rx_handle = s_i2s_rx,
        .tx_handle = s_i2s_tx,
    };
    s_i2s_data_if = audio_codec_new_i2s_data(&i2s_cfg);
    ESP_RETURN_ON_FALSE(s_i2s_data_if != NULL, ESP_FAIL, TAG, "audio_codec_new_i2s_data failed");

    ESP_LOGI(TAG, "I2S initialized");
    return ESP_OK;
}

/**
 * @brief Allocate and configure a new ES8311 codec interface
 *
 * Creates the GPIO, I2C control, and ES8311 codec abstraction layers used
 * by both the speaker and microphone codec devices.  The codec is always
 * configured for bidirectional (ADC+DAC) operation so that a single ES8311
 * instance can serve both directions.
 *
 * @note  Caller owns the returned pointer; it is passed to esp_codec_dev_new()
 *        and freed implicitly when that device is deleted.
 *
 * @return Pointer to the codec interface, or NULL on allocation failure.
 */
static const audio_codec_if_t *s_es8311_new(void)
{
    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port       = I2C_NUM_0,
        .addr       = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = (void *)bsp_i2c_get_handle(),
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    es8311_codec_cfg_t es8311_cfg = {
        .ctrl_if    = ctrl_if,
        .gpio_if    = gpio_if,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .pa_pin     = BSP_POWER_AMP_IO,
        .use_mclk   = true,
        .hw_gain    = { .pa_voltage = 5.0f, .codec_dac_voltage = 3.3f },
    };
    return es8311_codec_new(&es8311_cfg);
}

/**
 * @brief Lazily initialize I2C and I2S if not already done
 *
 * Called at the start of each codec-init function so that neither
 * bsp_audio_init() nor bsp_i2c_init() need to be called explicitly
 * before the first codec is created.
 */
static void s_ensure_audio_init(void)
{
    if (s_i2s_data_if == NULL) {
        ESP_ERROR_CHECK(bsp_i2c_init());
        ESP_ERROR_CHECK(bsp_audio_init(NULL));
    }
}

/**
 * @brief Create a codec device handle configured for speaker output
 *
 * Lazily initializes I2C and I2S if bsp_audio_init() has not been called
 * yet, then constructs an esp_codec_dev speaker device backed by the shared
 * I2S TX channel and the on-board ES8311 codec.
 *
 * The caller is responsible for opening the device at the desired sample
 * rate and setting the output volume before writing audio data:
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
 * @return  Valid esp_codec_dev_handle_t on success, NULL on failure.
 */
esp_codec_dev_handle_t bsp_audio_codec_speaker_init(void)
{
    s_ensure_audio_init();
    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = s_es8311_new(),
        .data_if  = s_i2s_data_if,
    };
    return esp_codec_dev_new(&dev_cfg);
}

/**
 * @brief Create a codec device handle configured for microphone input
 *
 * Lazily initializes I2C and I2S if bsp_audio_init() has not been called
 * yet, then constructs an esp_codec_dev microphone device backed by the
 * shared I2S RX channel and the on-board ES8311 codec.
 *
 * The caller is responsible for opening the device at the desired sample
 * rate before reading audio data:
 * @code
 *     esp_codec_dev_handle_t mic = bsp_audio_codec_microphone_init();
 *     esp_codec_dev_sample_info_t fs = { .bits_per_sample = 16,
 *                                        .channel = 1,
 *                                        .sample_rate = 16000 };
 *     esp_codec_dev_open(mic, &fs);
 *     esp_codec_dev_read(mic, pcm_buf, buf_len);
 * @endcode
 *
 * @return  Valid esp_codec_dev_handle_t on success, NULL on failure.
 */
esp_codec_dev_handle_t bsp_audio_codec_microphone_init(void)
{
    s_ensure_audio_init();
    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN,
        .codec_if = s_es8311_new(),
        .data_if  = s_i2s_data_if,
    };
    return esp_codec_dev_new(&dev_cfg);
}
