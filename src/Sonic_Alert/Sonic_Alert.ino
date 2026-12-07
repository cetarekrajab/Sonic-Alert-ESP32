// Sonic Alert: ESP32 sound detection with configurable Telegram alerts.

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ArduinoJson.h>
#include <arduinoFFT.h>
#include <driver/i2s.h>
#include <time.h>
#include <math.h>
#include <algorithm>
#include <limits.h>

// Wi-Fi and Telegram settings.
const char* ssid = "";
const char* password = "";

#define BOT_TOKEN ""
#define CHAT_ID ""

// Communication and FFT objects.
WiFiClientSecure* secured_client;
UniversalTelegramBot* bot;
ArduinoFFT<double>* FFT;

const char* ntpServer = "pool.ntp.org";

// Time settings.
const long gmtOffset_sec = 0;
const int daylightOffset_sec = 0;

// Hardware pin assignments.

const int micWS = 25;
const int micSCK = 26;
const int micSD = 33;

const int highPin = 21;
const int wifiLedPin = 23;

const i2s_port_t I2S_PORT = I2S_NUM_0;

// Audio sampling settings.
const uint16_t samples = 256;
const uint16_t i2sWords = samples * 2;

const double samplingFrequency = 16000.0;

int32_t i2sBuffer[i2sWords];
double vReal[samples];
double vImag[samples];

// Sound detection and alert settings.

unsigned long lastNotificationTime = 0;
const unsigned long coolDownInterval = 6000;

unsigned long ledStartTime = 0;
unsigned long lastLedToggle = 0;
bool ledsOn = false;

unsigned long soundAboveThresholdSince = 0;
bool soundEventTriggered = false;
unsigned long requiredSoundDurationMs = 150;

int soundThreshold = 180000;

// Optional custom frequency filter.
bool customFrequencyEnabled = false;
double customFrequencyMin = 0.0;
double customFrequencyMax = 8000.0;

// Frequency bands enabled by default.
bool enabledBands[5] = { true, true, true, true, true };

unsigned long mutedUntil = 0;
unsigned long lastBotCheck = 0;
unsigned long botCheckInterval = 1000;

int countLow = 0;
int countMid = 0;
int countHigh = 0;

bool energySaveMode = false;
bool detectionEnabled = true;
int loopDelay = 20;

// Function declarations.

void handleNewMessages(int numNewMessages);
String getTimestamp();
void sendTelegramAlert(String message);
int getFrequencyBand(double frequency);
bool frequencyIsSelected(double frequency, int band);
bool isPotentialImpactSound(double rms, double peakToPeak, const double bandEnergy[5]);
String getBandName(int band);
bool setupMicrophone();
bool readMicrophone(double& rms, double& peakFrequency,
                    double& peakToPeak, double bandEnergy[5]);

// Initialize hardware and network services.

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("==================================");
  Serial.println("       SONIC ALERT SYSTEM");
  Serial.println("==================================");
  Serial.println("Initializing INMP441 microphone...");

  secured_client = new WiFiClientSecure();
  secured_client->setInsecure();

  bot = new UniversalTelegramBot(
    BOT_TOKEN,
    *secured_client
  );

  FFT = new ArduinoFFT<double>(
    vReal,
    vImag,
    samples,
    samplingFrequency
  );

  pinMode(highPin, OUTPUT);
  pinMode(wifiLedPin, OUTPUT);

  digitalWrite(highPin, LOW);
  digitalWrite(wifiLedPin, LOW);

  if (!setupMicrophone()) {
    Serial.println("Microphone initialization failed!");

    while (true) {
      delay(1000);
    }
  }

  WiFi.setSleep(false);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  Serial.print("Connecting to Wi-Fi");

  unsigned long wifiStart = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - wifiStart < 30000) {
    digitalWrite(
      wifiLedPin,
      !digitalRead(wifiLedPin)
    );

    delay(300);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    digitalWrite(wifiLedPin, HIGH);

    Serial.println();
    Serial.println("Wi-Fi connected successfully!");

    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());

    configTime(
      gmtOffset_sec,
      daylightOffset_sec,
      ntpServer
    );

    Serial.println(
      "Sonic Alert is online and ready for Telegram."
    );
  } else {
    digitalWrite(wifiLedPin, LOW);

    Serial.println();
    Serial.println(
      "Wi-Fi connection failed. Retrying in loop."
    );
  }

  Serial.print("Initial RMS amplitude threshold: ");
  Serial.println(soundThreshold);
}

// Initialize the INMP441 I2S interface.

bool setupMicrophone() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(
      I2S_MODE_MASTER | I2S_MODE_RX
    ),
    .sample_rate = 16000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 4,
    .dma_buf_len = 128,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  esp_err_t result = i2s_driver_install(
    I2S_PORT,
    &config,
    0,
    NULL
  );

  if (result != ESP_OK) {
    Serial.printf(
      "I2S driver installation error: %d\n",
      result
    );
    return false;
  }

  i2s_pin_config_t pins = {
    .bck_io_num = micSCK,
    .ws_io_num = micWS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = micSD
  };

  result = i2s_set_pin(I2S_PORT, &pins);

  if (result != ESP_OK) {
    Serial.printf(
      "I2S pin configuration error: %d\n",
      result
    );

    i2s_driver_uninstall(I2S_PORT);
    return false;
  }

  i2s_zero_dma_buffer(I2S_PORT);

  Serial.println("INMP441 initialized successfully.");
  return true;
}

// Read audio and calculate sound features.

bool readMicrophone(
  double& rms,
  double& peakFrequency,
  double& peakToPeak,
  double bandEnergy[5]
) {
  size_t bytesRead = 0;

  esp_err_t result = i2s_read(
    I2S_PORT,
    i2sBuffer,
    sizeof(i2sBuffer),
    &bytesRead,
    pdMS_TO_TICKS(1000)
  );

  if (result != ESP_OK ||
      bytesRead < sizeof(i2sBuffer)) {
    Serial.println("I2S microphone read failed.");
    return false;
  }

  double evenEnergy = 0.0;
  double oddEnergy = 0.0;

  for (uint16_t i = 0; i < samples; i++) {
    int32_t evenSample = i2sBuffer[2 * i] >> 8;
    int32_t oddSample = i2sBuffer[2 * i + 1] >> 8;

    evenEnergy +=
      (double)evenSample * evenSample;

    oddEnergy +=
      (double)oddSample * oddSample;
  }

  int activeSlot = (evenEnergy >= oddEnergy) ? 0 : 1;

  int32_t minSample = INT32_MAX;
  int32_t maxSample = INT32_MIN;
  double sumSquares = 0.0;

  for (uint16_t i = 0; i < samples; i++) {
    int32_t sample =
      i2sBuffer[2 * i + activeSlot] >> 8;

    vReal[i] = (double)sample;
    vImag[i] = 0.0;

    if (sample < minSample) {
      minSample = sample;
    }

    if (sample > maxSample) {
      maxSample = sample;
    }

    sumSquares +=
      (double)sample * (double)sample;
  }

  rms = sqrt(sumSquares / samples);

  peakToPeak =
    (double)maxSample - (double)minSample;

  FFT->windowing(
    FFTWindow::Hamming,
    FFTDirection::Forward
  );

  FFT->compute(FFTDirection::Forward);
  FFT->complexToMagnitude();

  for (int b = 0; b < 5; b++) bandEnergy[b] = 0.0;
  for (int k = 1; k < samples / 2; k++) {
    double frequency = k * samplingFrequency / samples;
    double magnitude = vReal[k];
    double energy = magnitude * magnitude;
    int band = getFrequencyBand(frequency);
    if (band >= 1 && band <= 5) bandEnergy[band - 1] += energy;
  }

  int peakBin = 1;
  for (int k = 2; k < samples / 2; k++) {
    if (vReal[k] > vReal[peakBin]) {
      peakBin = k;
    }
  }

  double binOffset = 0.0;
  if (peakBin > 1 && peakBin < (samples / 2) - 1) {
    double left = vReal[peakBin - 1];
    double center = vReal[peakBin];
    double right = vReal[peakBin + 1];
    double denominator = left - 2.0 * center + right;

    if (fabs(denominator) > 1e-12) {
      binOffset = 0.5 * (left - right) / denominator;
      binOffset = constrain(binOffset, -0.5, 0.5);
    }
  }

  peakFrequency =
    (peakBin + binOffset) * samplingFrequency / samples;
  peakFrequency = constrain(peakFrequency, 0.0, samplingFrequency / 2.0);

  return true;
}

// Handle connections, commands, and sound detection.

void loop() {
  if (WiFi.status() == WL_CONNECTED) {
    digitalWrite(wifiLedPin, HIGH);
  } else {
    digitalWrite(wifiLedPin, LOW);

    static unsigned long lastReconnectAttempt = 0;

    if (millis() - lastReconnectAttempt >= 10000) {
      lastReconnectAttempt = millis();

      Serial.println("Reconnecting to Wi-Fi...");
      WiFi.disconnect();
      WiFi.begin(ssid, password);
    }
  }

  if (WiFi.status() == WL_CONNECTED &&
      millis() - lastBotCheck >= botCheckInterval) {

    Serial.println("Polling Telegram API...");

    int numNewMessages = bot->getUpdates(
      bot->last_message_received + 1
    );

    while (numNewMessages > 0) {
      handleNewMessages(numNewMessages);

      numNewMessages = bot->getUpdates(
        bot->last_message_received + 1
      );
    }

    lastBotCheck = millis();
  }

  // Blink the yellow LED for a possible sharp impact.
  if (ledsOn) {
    if (millis() - ledStartTime >= 1000) {
      digitalWrite(highPin, LOW);
      ledsOn = false;
    } else if (millis() - lastLedToggle >= 100) {
      digitalWrite(highPin, !digitalRead(highPin));
      lastLedToggle = millis();
    }
  }

  if (!detectionEnabled) {
    soundAboveThresholdSince = 0;
    delay(loopDelay);
    return;
  }

  double rms = 0.0;
  double peakFrequency = 0.0;
  double peakToPeak = 0.0;
  double bandEnergy[5] = {0, 0, 0, 0, 0};

  if (!readMicrophone(
        rms,
        peakFrequency,
        peakToPeak,
        bandEnergy)) {
    delay(50);
    return;
  }

  double totalBandEnergy = 0.0;
  for (int b = 0; b < 5; b++) totalBandEnergy += bandEnergy[b];

  Serial.printf(
    "RMS: %.1f | Peak-to-peak: %.0f | Frequency: %.1f Hz | ",
    rms, peakToPeak, peakFrequency
  );
  Serial.print("Band energy (%): ");
  for (int b = 0; b < 5; b++) {
    double percent = totalBandEnergy > 0.0
      ? 100.0 * bandEnergy[b] / totalBandEnergy : 0.0;
    Serial.printf("B%d=%.1f%% ", b + 1, percent);
  }
  Serial.println();

  // Apply the RMS threshold and selected frequency filter.
  if (rms >= soundThreshold) {
    if (soundAboveThresholdSince == 0) {
      soundAboveThresholdSince = millis();
    }

    unsigned long sustainedMs =
      millis() - soundAboveThresholdSince;

    Serial.printf(
      "ABOVE RMS GATE | Sustained: %lu/%lu ms\n",
      sustainedMs,
      requiredSoundDurationMs
    );

    if (sustainedMs >= requiredSoundDurationMs &&
        !soundEventTriggered) {
      int band = getFrequencyBand(peakFrequency);

      if (band >= 1 && frequencyIsSelected(peakFrequency, band)) {
        String timestamp = getTimestamp();
        String bandName = getBandName(band);

        if (band <= 2) {
          countLow++;
        } else if (band <= 4) {
          countMid++;
        } else {
          countHigh++;
        }

        // Blink only when the sound resembles a sharp, broadband impact.
        if (isPotentialImpactSound(rms, peakToPeak, bandEnergy)) {
          digitalWrite(highPin, HIGH);
          ledStartTime = millis();
          lastLedToggle = millis();
          ledsOn = true;
        }

        String alertMessage =
          "Sonic Alert: Sound matched your frequency settings\n"
          "Frequency: " + String(peakFrequency, 1) + " Hz\n" +
          "Band: " + bandName + "\n" +
          "RMS amplitude: " + String(rms, 0) + "\n" +
          "Duration: " + String(sustainedMs) + " ms\n" +
          timestamp;

        sendTelegramAlert(alertMessage);
      } else {
        Serial.println("Sound filtered out by frequency settings.");
      }

      soundEventTriggered = true;
    }
  } else {
    soundAboveThresholdSince = 0;
    soundEventTriggered = false;
    Serial.println("Below RMS noise gate");
  }

  delay(loopDelay);
}

// Handle Telegram commands.

void handleNewMessages(int numNewMessages) {
  for (int i = 0; i < numNewMessages; i++) {
    String chat_id =
      String(bot->messages[i].chat_id);

    String text =
      bot->messages[i].text;

    if (chat_id != CHAT_ID) {
      bot->sendMessage(
        chat_id,
        "Unauthorized user.",
        ""
      );
      continue;
    }

    if (text == "/start" || text == "/help") {
      String help =
        "SONIC ALERT | COMMANDS\n"
        "/enable - Start monitoring\n"
        "/disable - Pause monitoring\n"
        "/status - Current settings\n"
        "/stats - Event counts\n"
        "/config - View settings\n"
        "/config threshold VALUE - Set RMS gate\n"
        "/config duration MS - Set duration\n"
        "/calibrate - Suggest noise threshold\n"
        "/freq MIN MAX - Set Hz range\n"
        "/freq off - Clear Hz range\n"
        "/band N on/off - Toggle band\n"
        "/bands - View all bands\n"
        "/allbands - Enable all bands\n"
        "/nobands - Disable all bands\n"
        "/mute - Mute alerts for 1 hour\n"
        "/unmute - Resume alerts\n"
        "/sleep - Slower monitoring\n"
        "/wakeup - Normal monitoring\n"
        "/help - Show this list";

      bot->sendMessage(CHAT_ID, help, "");
    }

    else if (text == "/status") {
      String statusMsg =
        "System Status:\n";

      statusMsg +=
        "Wi-Fi: " +
        String(
          WiFi.status() == WL_CONNECTED
            ? "Connected"
            : "Disconnected"
        ) + "\n";

      statusMsg +=
        "Microphone: INMP441 I2S\n";

      statusMsg +=
        "Sound Detection: " +
        String(detectionEnabled ? "ENABLED" : "PAUSED") + "\n";

      statusMsg +=
        "RMS Noise Gate: " +
        String(soundThreshold) + "\n";

      statusMsg +=
        "Required Sound Duration: " +
        String(requiredSoundDurationMs) + " ms\n";

      statusMsg += "Custom Frequency Filter: ";
      if (customFrequencyEnabled) {
        statusMsg += String(customFrequencyMin, 0) + "-" +
          String(customFrequencyMax, 0) + " Hz\n";
      } else {
        statusMsg += "OFF\n";
      }

      statusMsg += "Enabled Bands: ";
      for (int b = 1; b <= 5; b++) {
        if (enabledBands[b - 1]) {
          statusMsg += String(b) + " ";
        }
      }
      statusMsg += "\n";

      statusMsg +=
        "Energy Saving: " +
        String(
          energySaveMode
            ? "ACTIVE"
            : "OFF"
        ) + "\n";

      if (millis() < mutedUntil) {
        statusMsg +=
          "Mute: Active (" +
          String(
            (mutedUntil - millis()) / 1000
          ) + " seconds remaining)\n";
      } else {
        statusMsg += "Mute: Disabled\n";
      }

      statusMsg += getTimestamp();

      bot->sendMessage(
        CHAT_ID,
        statusMsg,
        ""
      );
    }

    else if (text == "/enable") {
      detectionEnabled = true;
      soundAboveThresholdSince = 0;
      soundEventTriggered = false;
      bot->sendMessage(
        CHAT_ID,
        "Sound detection enabled. Sonic Alert is monitoring sounds again.",
        ""
      );
    }

    else if (text == "/disable") {
      detectionEnabled = false;
      soundAboveThresholdSince = 0;
      soundEventTriggered = false;
      digitalWrite(highPin, LOW);
      ledsOn = false;
      bot->sendMessage(
        CHAT_ID,
        "Sound detection paused. Wi-Fi and Telegram control remain active. Send /enable to resume monitoring.",
        ""
      );
    }

    else if (text == "/stats") {
      String statsMsg =
        "Event Statistics:\n";

      statsMsg +=
        "Bands 1-2 (Low / Low-mid): " +
        String(countLow) + "\n";

      statsMsg +=
        "Bands 3-4 (Mid / High-mid): " +
        String(countMid) + "\n";

      statsMsg +=
        "Band 5 (High-Frequency): " +
        String(countHigh) + "\n";

      statsMsg += getTimestamp();

      bot->sendMessage(
        CHAT_ID,
        statsMsg,
        ""
      );
    }

    else if (text == "/mute") {
      mutedUntil = millis() + 3600000UL;

      bot->sendMessage(
        CHAT_ID,
        "Notifications muted for 1 hour. LEDs remain active.",
        ""
      );
    }

    else if (text == "/unmute") {
      mutedUntil = 0;

      bot->sendMessage(
        CHAT_ID,
        "Notifications unmuted. " +
        getTimestamp(),
        ""
      );
    }

    else if (text == "/config" || text.startsWith("/config ")) {
      String args = text.substring(7);
      args.trim();
      if (args.length() == 0) {
        bot->sendMessage(CHAT_ID,
          "Current settings\nRMS threshold: " + String(soundThreshold) +
          "\nRequired duration: " + String(requiredSoundDurationMs) + " ms" +
          "\nSet threshold: /config threshold 180000" +
          "\nSet duration: /config duration 150", "");
      } else if (args.startsWith("threshold ")) {
        long value = args.substring(10).toInt();
        if (value > 0) {
          soundThreshold = (int)value;
          bot->sendMessage(CHAT_ID, "RMS threshold set to " + String(soundThreshold) + ".", "");
        } else {
          bot->sendMessage(CHAT_ID, "Use /config threshold 180000 (positive value).", "");
        }
      } else if (args.startsWith("duration ")) {
        long value = args.substring(9).toInt();
        if (value >= 0 && value <= 10000) {
          requiredSoundDurationMs = (unsigned long)value;
          soundAboveThresholdSince = 0;
          soundEventTriggered = false;
          bot->sendMessage(CHAT_ID, "Required sound duration set to " + String(requiredSoundDurationMs) + " ms.", "");
        } else {
          bot->sendMessage(CHAT_ID, "Use /config duration 150 (0-10000 ms).", "");
        }
      } else {
        bot->sendMessage(CHAT_ID, "Use /config, /config threshold 180000, or /config duration 150.", "");
      }
    }

    else if (text == "/calibrate") {
      bot->sendMessage(CHAT_ID, "Calibrating background noise for 5 seconds. Keep the area quiet.", "");
      const unsigned long calibrationMs = 5000;
      double readings[320];
      int readingCount = 0;
      unsigned long started = millis();
      while (millis() - started < calibrationMs && readingCount < 320) {
        double rms = 0.0, peakFrequency = 0.0, peakToPeak = 0.0;
        double bandEnergy[5] = {0, 0, 0, 0, 0};
        if (readMicrophone(rms, peakFrequency, peakToPeak, bandEnergy)) {
          readings[readingCount++] = rms;
        }
      }
      if (readingCount < 10) {
        bot->sendMessage(CHAT_ID, "Calibration failed: not enough microphone readings. Check the microphone and try again.", "");
      } else {
        std::sort(readings, readings + readingCount);
        int percentileIndex = (int)(0.95 * (readingCount - 1));
        double noise95 = readings[percentileIndex];
        long suggested = (long)(noise95 * 1.5);
        if (suggested < 1) suggested = 1;
        if (suggested > 2147483647L) suggested = 2147483647L;
        bot->sendMessage(CHAT_ID,
          "Calibration complete\nReadings: " + String(readingCount) +
          "\n95th percentile background RMS: " + String(noise95, 0) +
          "\nSuggested threshold (x1.5): " + String(suggested) +
          "\nCurrent threshold unchanged: " + String(soundThreshold) +
          "\nTo apply: /config threshold " + String(suggested), "");
      }
    }

    else if (text.startsWith("/threshold")) {
      int spaceIndex = text.indexOf(' ');

      if (spaceIndex > 0) {
        long newThresh =
          text.substring(spaceIndex + 1).toInt();

        if (newThresh > 0 &&
            newThresh <= 2147483647L) {
          soundThreshold = (int)newThresh;

          bot->sendMessage(
            CHAT_ID,
            "RMS noise gate updated to: " +
            String(soundThreshold),
            ""
          );
        } else {
          bot->sendMessage(
            CHAT_ID,
            "Invalid threshold. Example: /threshold 180000",
            ""
          );
        }
      } else {
        bot->sendMessage(
          CHAT_ID,
          "Current RMS noise gate: " +
          String(soundThreshold) +
          "\nExample: /threshold 180000",
          ""
        );
      }
    }

    else if (text == "/freq" || text.startsWith("/freq ")) {
      String args = text.substring(5);
      args.trim();
      if (args.equalsIgnoreCase("off")) {
        customFrequencyEnabled = false;
        bot->sendMessage(CHAT_ID, "Custom frequency filter disabled. Enabled bands still apply.", "");
      } else {
        int splitAt = args.indexOf(' ');
        if (splitAt > 0) {
          double lowHz = args.substring(0, splitAt).toDouble();
          double highHz = args.substring(splitAt + 1).toDouble();
          if (lowHz >= 0 && highHz > lowHz && highHz <= samplingFrequency / 2.0) {
            customFrequencyMin = lowHz;
            customFrequencyMax = highHz;
            customFrequencyEnabled = true;
            bot->sendMessage(CHAT_ID, "Custom dominant-frequency range set to " +
              String(lowHz, 0) + "-" + String(highHz, 0) +
              " Hz. RMS threshold remains separate.", "");
          } else {
            bot->sendMessage(CHAT_ID, "Invalid range. Example: /freq 1500 3000\nUse 0-8000 Hz maximum.", "");
          }
        } else {
          String current = customFrequencyEnabled
            ? String(customFrequencyMin, 0) + "-" + String(customFrequencyMax, 0) + " Hz"
            : String("OFF");
          bot->sendMessage(CHAT_ID, "Custom frequency filter: " + current +
            "\nExample: /freq 1500 3000\nDisable: /freq off", "");
        }
      }
    }

    else if (text == "/bands") {
      String msg = "Frequency bands (dominant peak):\n";
      for (int b = 1; b <= 5; b++) {
        msg += "Band " + String(b) + " - " + getBandName(b) + ": " +
          String(enabledBands[b - 1] ? "ON" : "OFF") + "\n";
      }
      msg += "Custom frequency range: ";
      msg += customFrequencyEnabled ? String(customFrequencyMin, 0) + "-" + String(customFrequencyMax, 0) + " Hz" : String("OFF");
      bot->sendMessage(CHAT_ID, msg, "");
    }

    else if (text == "/allbands") {
      for (int b = 0; b < 5; b++) enabledBands[b] = true;
      bot->sendMessage(CHAT_ID, "All five frequency bands enabled.", "");
    }

    else if (text == "/nobands") {
      for (int b = 0; b < 5; b++) enabledBands[b] = false;
      bot->sendMessage(CHAT_ID, "All frequency bands disabled. No sound alerts will be sent until a band is enabled.", "");
    }

    else if (text.startsWith("/band ")) {
      int firstSpace = text.indexOf(' ');
      int secondSpace = text.indexOf(' ', firstSpace + 1);
      if (secondSpace > 0) {
        int bandNum = text.substring(firstSpace + 1, secondSpace).toInt();
        String setting = text.substring(secondSpace + 1);
        setting.trim();
        setting.toLowerCase();
        if (bandNum >= 1 && bandNum <= 5 && (setting == "on" || setting == "off")) {
          enabledBands[bandNum - 1] = (setting == "on");
          bot->sendMessage(CHAT_ID, "Band " + String(bandNum) + " " + String(setting == "on" ? "enabled" : "disabled") + ".", "");
        } else {
          bot->sendMessage(CHAT_ID, "Use /band 1 on or /band 1 off. Band number must be 1-5.", "");
        }
      } else {
        bot->sendMessage(CHAT_ID, "Use /band 1 on or /band 1 off.", "");
      }
    }

    else if (text == "/sleep") {
      energySaveMode = true;
      loopDelay = 200;
      botCheckInterval = 10000;

      bot->sendMessage(
        CHAT_ID,
        "Energy Saving Mode ENABLED. Monitoring continues at a slower rate.",
        ""
      );
    }

    else if (text == "/wakeup") {
      energySaveMode = false;
      loopDelay = 20;
      botCheckInterval = 1000;

      bot->sendMessage(
        CHAT_ID,
        "Energy Saving Mode DISABLED. Normal operation resumed.",
        ""
      );
    }
  }
}

// Frequency-band and impact-detection helpers.
int getFrequencyBand(double frequency) {
  if (frequency < 0 || frequency > samplingFrequency / 2.0) return 0;
  if (frequency < 250.0) return 1;
  if (frequency < 500.0) return 2;
  if (frequency < 1500.0) return 3;
  if (frequency < 3000.0) return 4;
  return 5;
}

String getBandName(int band) {
  switch (band) {
    case 1: return "Low (<250 Hz)";
    case 2: return "Low-mid (250-499 Hz)";
    case 3: return "Mid (500-1499 Hz)";
    case 4: return "High-mid (1500-2999 Hz)";
    case 5: return "High (3000-8000 Hz)";
    default: return "Out of range";
  }
}

bool frequencyIsSelected(double frequency, int band) {
  if (band < 1 || band > 5) return false;
  if (!enabledBands[band - 1]) return false;
  if (customFrequencyEnabled &&
      (frequency < customFrequencyMin || frequency > customFrequencyMax)) {
    return false;
  }
  return true;
}

// Identify possible impacts using amplitude and frequency spread.
bool isPotentialImpactSound(double rms, double peakToPeak, const double bandEnergy[5]) {
  if (rms < soundThreshold || rms <= 0.0) return false;
  if (peakToPeak < rms * 3.0) return false;

  double total = 0.0;
  for (int b = 0; b < 5; b++) total += bandEnergy[b];
  if (total <= 0.0) return false;

  int activeBands = 0;
  for (int b = 0; b < 5; b++) {
    if (bandEnergy[b] / total >= 0.08) activeBands++;
  }
  return activeBands >= 3;
}

// Format the current timestamp.

String getTimestamp() {
  struct tm timeinfo;

  if (!getLocalTime(&timeinfo, 0)) {
    return "[Time Sync Pending]";
  }

  char timeBuffer[64];

  strftime(
    timeBuffer,
    sizeof(timeBuffer),
    "[%Y-%m-%d %H:%M:%S]",
    &timeinfo
  );

  return String(timeBuffer);
}

// Send Telegram alerts with mute and cooldown checks.

void sendTelegramAlert(String message) {
  if (millis() < mutedUntil) {
    Serial.println("Alert muted.");
    return;
  }

  if (millis() - lastNotificationTime <
      coolDownInterval &&
      lastNotificationTime != 0) {
    Serial.println("Alert skipped: cooldown active.");
    return;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Sending Telegram alert...");

    bool sent = bot->sendMessage(
      CHAT_ID,
      message,
      ""
    );

    if (sent) {
      Serial.println("Telegram alert sent.");
      lastNotificationTime = millis();
    } else {
      Serial.println("Telegram alert failed.");
    }
  } else {
    Serial.println(
      "Telegram alert failed: Wi-Fi disconnected."
    );
  }
}
