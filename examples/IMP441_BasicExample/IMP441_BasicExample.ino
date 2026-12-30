
/**
 * @file IMP441_BasicExample.ino
 * @brief Basic example of using ESP32Feature28 library with IMP441 microphone
 *
 * @details
 * This example demonstrates:
 * 1. I2S configuration to read audio data from IMP441/INMP441 microphone
 * 2. Feeding audio data into Feature28Extractor
 * 3. Computing and displaying 28 audio features
 *
 * @details
 * ESP32 Arduino Core compatibility:
 * - ESP32 Core 3.x: Uses Legacy I2S Driver (driver/i2s.h)
 * - ESP32 Core 4.x: Uses I2S Standard Driver (driver/i2s_std.h)
 *
 * The I2S driver is selected automatically based on the ESP32
 * Arduino Core version. No manual code changes are required.
 *
 * Hardware connection (ESP32-S3 + IMP441):
 * - IMP441 SCK  -> GPIO 12 (BCLK)
 * - IMP441 WS   -> GPIO 11 (LRCK/Word Select)
 * - IMP441 SD   -> GPIO 10 (Data In)
 * - IMP441 L/R  -> GND (LEFT channel)
 * - IMP441 VDD  -> 3.3V
 * - IMP441 GND  -> GND
 *
 * @note Adjust GPIO pins to match your board.
 * @note The microphone must be configured to output LEFT channel.
 *
 * @author Huu-Phuoc Nguyen
 * @date 2025-12-26
 */

#include <Arduino.h>
#include <esp_arduino_version.h>

// =====================================================
// ESP32 CORE VERSION DETECTION
// =====================================================

/**
 * @brief Select I2S driver according to ESP32 Core version
 *
 * ESP32 Arduino Core 3.x:
 * Uses the Legacy I2S Driver.
 *
 * ESP32 Arduino Core 4.x:
 * Uses the new I2S Standard Driver.
 *
 * This allows the same example to work with both
 * ESP32 Arduino Core 3.x and 4.x.
 */

#if ESP_ARDUINO_VERSION_MAJOR >= 4

  #include <driver/i2s_std.h>

  #define USE_NEW_I2S_DRIVER 1

  #pragma message("ESP32 Core 4.x: Using I2S Standard Driver")

#else

  #include <driver/i2s.h>

  #define USE_NEW_I2S_DRIVER 0

  #pragma message("ESP32 Core 3.x: Using Legacy I2S Driver")

#endif

// Include ESP32Feature28 library
#include <ESP32Feature28.h>


// =====================================================
// I2S CONFIGURATION FOR ESP32 + IMP441
// =====================================================

/**
 * @brief I2S port to use
 *
 * ESP32 has I2S_NUM_0 and I2S_NUM_1.
 * I2S_NUM_0 is used in this example.
 */
static constexpr auto I2S_PORT = I2S_NUM_0;


/**
 * @brief GPIO pin definitions for I2S
 *
 * Change these values to match your board.
 */
static const int PIN_I2S_BCLK = 12;  // Bit Clock (SCK)
static const int PIN_I2S_LRCK = 11;  // Word Select / Left-Right Clock (WS)
static const int PIN_I2S_DOUT = 10;  // Serial Data (SD) - Microphone output


/**
 * @brief Sample rate (Hz)
 *
 * 16000 Hz is a standard sample rate for speech processing.
 */
static const uint32_t SAMPLE_RATE = 16000;


/**
 * @brief Recording duration (seconds)
 *
 * Minimum approximately 2 seconds to obtain enough
 * frames for MFCC statistics.
 */
static const uint32_t RECORD_SECONDS = 2;


/**
 * @brief Total number of samples to record
 */
static const uint32_t TOTAL_SAMPLES = SAMPLE_RATE * RECORD_SECONDS;


/**
 * @brief Chunk size for each I2S read
 *
 * 512 samples.
 *
 * Core 3.x:
 * 512 x 2 bytes = 1024 bytes (16-bit PCM).
 *
 * Core 4.x:
 * Raw I2S data uses 32-bit slots.
 * 512 x 4 bytes = 2048 bytes.
 */
static const size_t CHUNK_SAMPLES = 512;


/**
 * @brief Audio buffer for Feature28Extractor
 *
 * Both I2S drivers convert their received audio
 * into signed 16-bit PCM samples before feeding
 * the feature extractor.
 */
static int16_t i2sChunk[CHUNK_SAMPLES];


/**
 * @brief Raw I2S buffer for ESP32 Core 4.x
 *
 * INMP441 provides 24-bit audio data in a 32-bit
 * I2S slot.
 *
 * The upper 16 bits are extracted and converted
 * into signed 16-bit PCM samples.
 */
#if USE_NEW_I2S_DRIVER

static int32_t i2sRawChunk[CHUNK_SAMPLES];

/**
 * @brief I2S RX channel handle for Core 4.x
 */
static i2s_chan_handle_t rxHandle = NULL;

#endif


/**
 * @brief Initialize Feature Extractor with sample rate
 */
Feature28Extractor extractor(SAMPLE_RATE);


// =====================================================
// I2S SETUP FUNCTION
// =====================================================

/**
 * @brief Configure and initialize I2S driver
 *
 * @details
 * The function automatically selects the appropriate
 * I2S driver according to the ESP32 Arduino Core version.
 *
 * Core 3.x:
 * - Legacy I2S Driver
 * - 16-bit samples
 * - Mono LEFT channel
 *
 * Core 4.x:
 * - I2S Standard Driver
 * - 32-bit I2S slots
 * - Mono LEFT channel
 *
 * Both configurations use:
 * - Master RX mode
 * - Sample rate: 16000 Hz
 * - Standard Philips I2S communication format
 *
 * @note IMP441/INMP441 outputs data on LEFT channel
 *       when L/R is connected to GND.
 *
 * @return true if initialization succeeds
 * @return false if initialization fails
 */
bool setupI2S() {

  esp_err_t err;

#if USE_NEW_I2S_DRIVER

  // =================================================
  // ESP32 CORE 4.x - NEW I2S STANDARD DRIVER
  // =================================================

  /**
   * @brief Configure I2S RX channel
   *
   * ESP32 is configured as I2S master receiver.
   */
  i2s_chan_config_t chanConfig =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);


  // Allocate I2S RX channel
  err = i2s_new_channel(
      &chanConfig,
      NULL,       // No TX channel
      &rxHandle
  );

  if (err != ESP_OK) {
    Serial.printf("Error creating I2S channel: %d\n", err);
    return false;
  }


  /**
   * @brief Configure I2S Standard mode
   *
   * Clock:
   * - Sample rate: 16000 Hz
   *
   * Slot:
   * - 32-bit data width
   * - Mono mode
   * - Philips I2S standard format
   *
   * GPIO:
   * - BCLK: GPIO 12
   * - WS: GPIO 11
   * - DIN: GPIO 10
   */
  i2s_std_config_t stdConfig = {

    .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_32BIT,
        I2S_SLOT_MODE_MONO
    ),

    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)PIN_I2S_BCLK,
      .ws = (gpio_num_t)PIN_I2S_LRCK,
      .dout = I2S_GPIO_UNUSED,
      .din = (gpio_num_t)PIN_I2S_DOUT,

      .invert_flags = {
        .mclk_inv = false,
        .bclk_inv = false,
        .ws_inv = false
      }
    }
  };


  // Select LEFT channel only
  stdConfig.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;


  // Initialize I2S Standard mode
  err = i2s_channel_init_std_mode(
      rxHandle,
      &stdConfig
  );

  if (err != ESP_OK) {
    Serial.printf("Error initializing I2S: %d\n", err);

    i2s_del_channel(rxHandle);
    rxHandle = NULL;

    return false;
  }


  // Enable I2S RX channel
  err = i2s_channel_enable(rxHandle);

  if (err != ESP_OK) {
    Serial.printf("Error enabling I2S: %d\n", err);

    i2s_del_channel(rxHandle);
    rxHandle = NULL;

    return false;
  }

#else

  // =================================================
  // ESP32 CORE 3.x - LEGACY I2S DRIVER
  // =================================================

  /**
   * @brief I2S configuration
   *
   * Mode:
   * - Master RX
   *
   * Sample rate:
   * - 16000 Hz
   *
   * Bits per sample:
   * - 16-bit
   *
   * Channel:
   * - Mono LEFT channel
   *
   * Communication format:
   * - Standard I2S
   */
  i2s_config_t i2sConfig = {

    .mode = (i2s_mode_t)(
        I2S_MODE_MASTER | I2S_MODE_RX
    ),

    .sample_rate = SAMPLE_RATE,

    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,

    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,

    .communication_format = I2S_COMM_FORMAT_I2S,

    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,

    .dma_buf_count = 8,

    .dma_buf_len = 256,

    .use_apll = false,

    .tx_desc_auto_clear = false,

    .fixed_mclk = 0
  };


  /**
   * @brief GPIO pin configuration
   */
  i2s_pin_config_t pinConfig = {

    .bck_io_num = PIN_I2S_BCLK,

    .ws_io_num = PIN_I2S_LRCK,

    .data_out_num = -1,

    .data_in_num = PIN_I2S_DOUT
  };


  // Install Legacy I2S driver
  err = i2s_driver_install(
      I2S_PORT,
      &i2sConfig,
      0,
      NULL
  );

  if (err != ESP_OK) {
    Serial.printf("Error installing I2S driver: %d\n", err);
    return false;
  }


  // Configure I2S GPIO pins
  err = i2s_set_pin(
      I2S_PORT,
      &pinConfig
  );

  if (err != ESP_OK) {
    Serial.printf("Error setting I2S pins: %d\n", err);

    i2s_driver_uninstall(I2S_PORT);

    return false;
  }


  // Clear DMA buffer
  i2s_zero_dma_buffer(I2S_PORT);

#endif


  Serial.println("I2S initialized successfully!");

#if USE_NEW_I2S_DRIVER
  Serial.println("I2S Driver: Standard Driver (Core 4.x)");
#else
  Serial.println("I2S Driver: Legacy Driver (Core 3.x)");
#endif

  return true;
}


// =====================================================
// I2S READ FUNCTION
// =====================================================

/**
 * @brief Read audio samples from I2S microphone
 *
 * @details
 * This function provides a common interface for both
 * Legacy I2S Driver and I2S Standard Driver.
 *
 * Core 3.x:
 * - Reads 16-bit PCM data directly into i2sChunk.
 *
 * Core 4.x:
 * - Reads 32-bit raw I2S data into i2sRawChunk.
 * - Extracts the upper 16 bits.
 * - Converts the result into signed 16-bit PCM.
 *
 * The output format is always int16_t so that
 * Feature28Extractor can use the same input format
 * on both ESP32 Core versions.
 *
 * @param samplesRead Number of samples successfully read
 *
 * @return true if the read operation succeeds
 * @return false if an I2S error occurs
 */
bool readI2SAudio(size_t &samplesRead) {

  samplesRead = 0;

  esp_err_t err;

#if USE_NEW_I2S_DRIVER

  // =================================================
  // CORE 4.x - READ 32-BIT I2S DATA
  // =================================================

  size_t bytesRead = 0;

  err = i2s_channel_read(
      rxHandle,
      i2sRawChunk,
      sizeof(i2sRawChunk),
      &bytesRead,
      1000
  );

  // A read timeout is not a fatal error
  if (err == ESP_ERR_TIMEOUT) {
    return true;
  }

  if (err != ESP_OK) {
    Serial.printf("I2S read error: %d\n", err);
    return false;
  }


  // Calculate number of 32-bit samples received
  samplesRead = bytesRead / sizeof(int32_t);

  if (samplesRead == 0) {
    return true;
  }


  /**
   * @brief Convert 32-bit I2S data into 16-bit PCM
   *
   * INMP441 outputs 24-bit signed audio data
   * inside a 32-bit I2S slot.
   *
   * The audio data is MSB-aligned.
   *
   * Shifting right by 16 bits keeps the upper
   * 16 bits for Feature28Extractor.
   */
  for (size_t i = 0; i < samplesRead; i++) {

    i2sChunk[i] = (int16_t)(
        i2sRawChunk[i] >> 16
    );
  }

#else

  // =================================================
  // CORE 3.x - READ 16-BIT I2S DATA
  // =================================================

  size_t bytesRead = 0;

  err = i2s_read(
      I2S_PORT,
      (void*)i2sChunk,
      sizeof(i2sChunk),
      &bytesRead,
      portMAX_DELAY
  );

  if (err != ESP_OK) {
    Serial.printf("I2S read error: %d\n", err);
    return false;
  }


  // Calculate number of 16-bit samples received
  samplesRead = bytesRead / sizeof(int16_t);

#endif

  return true;
}


// =====================================================
// I2S CLEANUP FUNCTION
// =====================================================

/**
 * @brief Stop and release I2S driver resources
 *
 * @details
 * Core 3.x:
 * - Uninstall Legacy I2S driver.
 *
 * Core 4.x:
 * - Disable I2S RX channel.
 * - Delete I2S channel.
 */
void stopI2S() {

#if USE_NEW_I2S_DRIVER

  if (rxHandle != NULL) {

    i2s_channel_disable(rxHandle);

    i2s_del_channel(rxHandle);

    rxHandle = NULL;
  }

#else

  i2s_driver_uninstall(I2S_PORT);

#endif

  Serial.println("I2S driver stopped.");
}


// =====================================================
// SETUP AND MAIN LOOP
// =====================================================

/**
 * @brief Arduino setup function
 *
 * @details
 * This example performs the following operations:
 *
 * 1. Initialize Serial communication.
 * 2. Initialize I2S microphone.
 * 3. Reset Feature28Extractor.
 * 4. Record audio for 2 seconds.
 * 5. Feed audio samples into Feature28Extractor.
 * 6. Compute 28 audio features.
 * 7. Display extracted features and CSV data.
 */
void setup() {

  // =================================================
  // SERIAL INITIALIZATION
  // =================================================

  Serial.begin(115200);

  delay(500);


  Serial.println("\n========================================");
  Serial.println("ESP32Feature28 - IMP441 Basic Example");
  Serial.println("========================================\n");


  // Display ESP32 Core version
  Serial.printf(
      "ESP32 Arduino Core: %d.%d.%d\n",
      ESP_ARDUINO_VERSION_MAJOR,
      ESP_ARDUINO_VERSION_MINOR,
      ESP_ARDUINO_VERSION_PATCH
  );


  Serial.printf("Sample Rate: %lu Hz\n",
                (unsigned long)SAMPLE_RATE);

  Serial.printf("Recording Duration: %lu seconds\n",
                (unsigned long)RECORD_SECONDS);

  Serial.printf("Total Samples: %lu\n\n",
                (unsigned long)TOTAL_SAMPLES);


  // =================================================
  // I2S INITIALIZATION
  // =================================================

  Serial.println("Configuring I2S...");

  if (!setupI2S()) {

    Serial.println("ERROR: I2S initialization failed!");

    Serial.println("Please check microphone connections.");

    while (true) {
      delay(1000);
    }
  }


  // =================================================
  // FEATURE EXTRACTOR INITIALIZATION
  // =================================================

  Serial.println("Resetting feature extractor...");

  extractor.reset();


  // =================================================
  // AUDIO RECORDING
  // =================================================

  Serial.println("\nRecording audio...");

  Serial.println("Please make some sound!");


  uint32_t samplesReceived = 0;

  uint32_t lastProgress = 0;


  /**
   * @brief Read audio from I2S and feed into extractor
   *
   * Continue recording until the required number
   * of samples has been received.
   */
  while (samplesReceived < TOTAL_SAMPLES) {

    size_t samplesRead = 0;


    // Read audio data from microphone
    bool readSuccess = readI2SAudio(samplesRead);

    if (!readSuccess) {
      continue;
    }


    if (samplesRead == 0) {
      continue;
    }


    // Prevent feeding more samples than requested
    size_t remaining = TOTAL_SAMPLES - samplesReceived;

    if (samplesRead > remaining) {
      samplesRead = remaining;
    }


    // Feed audio data into Feature28Extractor
    extractor.feed(
        i2sChunk,
        samplesRead
    );


    // Update total samples received
    samplesReceived += samplesRead;


    // =================================================
    // RECORDING PROGRESS
    // =================================================

    uint32_t progress =
        (samplesReceived * 100) / TOTAL_SAMPLES;

    if (progress >= lastProgress + 10) {

      Serial.printf(
          "  Progress: %lu%%\n",
          (unsigned long)progress
      );

      lastProgress = progress;
    }
  }


  Serial.println("\nRecording completed!\n");


  // =================================================
  // DISPLAY PROCESSING STATISTICS
  // =================================================

  Serial.printf(
      "FFT Blocks Processed: %lu\n",
      (unsigned long)extractor.fftBlocksProcessed()
  );

  Serial.printf(
      "MFCC Frames Processed: %lu\n\n",
      (unsigned long)extractor.mfccFramesProcessed()
  );


  // =================================================
  // COMPUTE 28 FEATURES
  // =================================================

  Serial.println("Computing features...\n");


  float features[28];

  bool success = extractor.compute(features);


  if (success) {

    Serial.println("========================================");

    Serial.println("EXTRACTED FEATURES (28)");

    Serial.println("========================================\n");


    // =================================================
    // FEATURE 0-1: FREQUENCY DOMAIN FEATURES
    // =================================================

    Serial.println("--- Frequency Domain Features ---");

    Serial.printf(
        "[0] Peak Frequency:      %.2f Hz\n",
        features[0]
    );

    Serial.printf(
        "[1] Spectral Centroid:   %.2f Hz\n\n",
        features[1]
    );


    // =================================================
    // FEATURES 2-14: MFCC MEAN
    // =================================================

    Serial.println("--- MFCC Coefficients (Mean) ---");

    for (int i = 0; i < 13; i++) {

      Serial.printf(
          "[%2d] MFCC%02d mean:  %+.6f\n",
          2 + i,
          i + 1,
          features[2 + i]
      );
    }


    Serial.println();


    // =================================================
    // FEATURES 15-27: MFCC STANDARD DEVIATION
    // =================================================

    Serial.println("--- MFCC Coefficients (Std Dev) ---");

    for (int i = 0; i < 13; i++) {

      Serial.printf(
          "[%2d] MFCC%02d std:   %+.6f\n",
          15 + i,
          i + 1,
          features[15 + i]
      );
    }


    Serial.println("\n========================================");


    // =================================================
    // CSV OUTPUT FOR MACHINE LEARNING
    // =================================================

    Serial.println("\nCSV Format (for ML/Data Analysis):");


    // CSV header
    Serial.print("PeakFreq,Centroid");


    for (int i = 1; i <= 13; i++) {
      Serial.printf(",MFCC%d_mean", i);
    }


    for (int i = 1; i <= 13; i++) {
      Serial.printf(",MFCC%d_std", i);
    }


    Serial.println();


    // CSV feature values
    for (int i = 0; i < 28; i++) {

      if (i > 0) {
        Serial.print(",");
      }

      Serial.printf("%.6f", features[i]);
    }


    Serial.println("\n");

  } else {

    // =================================================
    // FEATURE COMPUTATION FAILED
    // =================================================

    Serial.println("Feature computation failed!");

    Serial.println("Possible reasons:");

    Serial.println("- Not enough audio data");

    Serial.println("- FFT blocks or MFCC frames = 0");

    Serial.println("- Incorrect I2S configuration");

    Serial.println("- Check microphone connection");

    Serial.println("- Check microphone channel selection");
  }


  // =================================================
  // CLEANUP I2S
  // =================================================

  stopI2S();


  Serial.println("\n========================================");

  Serial.println("Example completed. Reset to run again.");

  Serial.println("========================================\n");
}


/**
 * @brief Main loop - does nothing
 *
 * @details
 * This example runs once inside setup().
 *
 * Reset the ESP32 to run the example again.
 */
void loop() {

  // Do nothing.
  // You can add code here if you want to repeat recording.

  delay(2000);
}
