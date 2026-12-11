/*
  Read weather data from DHT22 data and photovoltaik panel voltage:
  * reads PV voltage from analog input on pin A0 (14.6V max, voltage divider ratio: 0.24)
  * reads DHT22 humidity and temperature on digital input

  Instruction how to connect the DHT22 sensor:
  * Connect pin 1 (on the left) of the sensor to +5V
    NOTE: If using a board with 3.3V logic like an Arduino Due connect pin 1 to 3.3V instead of 5V!
  * Connect pin 2 of the sensor to whatever your DHTPIN is
  * Connect pin 4 (on the right) of the sensor to GROUND
  * Connect a 10K resistor from pin 2 (data) to pin 1 (power) of the sensor
*/

#include <Adafruit_BME280.h>
#include <Adafruit_Sensor.h>

#include <ArduinoMqttClient.h>
#include <DHT.h>
#include <NTPClient.h>
#include <RTCZero.h>
#include <SPI.h>
#if defined(ARDUINO_SAMD_MKRWIFI1010) || defined(ARDUINO_SAMD_NANO_33_IOT) || defined(ARDUINO_AVR_UNO_WIFI_REV2)
#include <WiFiNINA.h>
#elif defined(ARDUINO_SAMD_MKR1000)
#include <WiFi101.h>
#endif
#include <WiFiUdp.h>
#include <cstdio>

#include "src/arduino_secrets.h"
#include "src/logging.h"
#include "src/read_weather_data.h"
#include "src/ringbuffer.h"
#include "src/scheduler.h"
#include "src/utils.h"
#include "src/watchdog.h"

// General config
constexpr uint32_t BUSY_LOOP_DELAY_MS{10U};
constexpr uint32_t RETRY_DELAY_MS{500U};
constexpr uint8_t MAX_RETRIES_WIFI{2U};
constexpr uint32_t TX_BUFFER_SIZE{200U};
constexpr bool PRINT_MEASUREMENTS{true};
constexpr uint32_t SAMPLING_TASK_INTERVAL_MS{2U * 1000U};
constexpr uint32_t DATA_TRANSMISSION_TASK_INTERVAL_MS{15U * 1000U};
constexpr uint8_t SAMPLING_TASK_SLOWDOWN_FACTOR_WHILE_DISCONNECTED{2U};
constexpr uint32_t MAX_NTP_RTC_TIMEDIFF_S{10U};
constexpr uint32_t HEARTBEAT_TASK_INTERVAL_MS{60U * 60U * 1000U};

// Reset the board if the main loop is stuck for longer than this. It must be longer than the
// longest legitimate blocking call: an MQTT connect attempt (TCP connect, waiting for the
// broker's answer, closing the socket on failure) can block for tens of seconds.
constexpr uint32_t WATCHDOG_TIMEOUT_MS{3U * 60U * 1000U};
constexpr unsigned long MQTT_CONNECTION_TIMEOUT_MS{10U * 1000U};

// This delay accounts for leaving MQTT clients (particularily Telegraf)
// enoough time to re-connect once connection to the broker was lost
constexpr uint32_t MQTT_MSG_SEND_DELAY_MS{8000U};
constexpr WeatherSensor WEATHER_SENSOR{WeatherSensor::BME280};

// Serial config
constexpr uint32_t SERIAL_BAUDRATE{9600U};
constexpr bool ENABLE_WAIT_FOR_CONNECTED_TERMINAL{false};

// ADC config
// Only channels with a non-zero voltage divider factor are sampled. Never configure A4/A5 on a
// Nano board (e.g. Nano 33 IoT): they are also the I2C pins SDA/SCL of the BME280 sensor, and
// analogRead() disconnects a pin from the I2C peripheral.
constexpr AdcConfig adc_config{
    .v_ref = 3.3F,
    .adc_bit_resolution = 12,
    .num_samples = 1 << 12,
    .voltage_divider_factor = {0.224F, 0.5F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F},
};

// Wifi config
constexpr WifiConfig wifi_config{.ssid = SECRETS_WIFI_SSID,
                                 .password = SECRETS_WIFI_PASSWORD,
                                 .enableListMacAddress = true,
                                 .enableScanAndListWifiNetworks = false,
                                 .max_retries_wifi = MAX_RETRIES_WIFI,
                                 .retry_delay_ms = RETRY_DELAY_MS};

// MQTT config
constexpr MqttConfig mqtt_config{.server_ip = SECRETS_MQTT_SERVER_IP,
                                 .server_port = SECRETS_MQTT_SERVER_PORT,
                                 .username = SECRETS_MQTT_USERNAME,
                                 .password = SECRETS_MQTT_PASSWORD};
#define SW_VERSION "dev"
#define LOCATION "balkon"
constexpr const char *TOPIC_MEASUREMENTS = "watering/" LOCATION "/" SW_VERSION "/measurements";
constexpr const char *TOPIC_LOGGING = "watering/" LOCATION "/" SW_VERSION "/logging";

// NTP config
constexpr int8_t UTC_TO_CET_OFFSET_H{2};
// The Nano 33 IoT has no 32 kHz crystal, so the RTC runs from the SAMD21's internal low-power
// oscillator, which is ~0.8 % slow (~15 s per 30 min). Hence the RTC is synced frequently.
constexpr uint32_t NTP_SYNC_EVERY_NTH_MQTT_TRANSMISSION{2U};

// DHT22 sensor config
constexpr uint8_t DHTPIN = 5U; // Digital pin connected to the DHT sensor

///////////////////////////////////////////////////////////////////////////////////////////
// Global variables & helper functions
///////////////////////////////////////////////////////////////////////////////////////////
// Either use DHT22 (relatively inaccurate) or BME280 sensor:
DHT dht(DHTPIN, DHT22);
Adafruit_BME280 bme_sensor;

// WiFi & MQTT broker clients
WiFiClient wificlient;
MqttClient mqttclient(wificlient);
WiFiUDP wifi_udp_client;

// NTP and RTC client
NTPClient ntp_client(wifi_udp_client, "pool.ntp.org");
RTCZero rtc;

utils::Ringbuffer<WeatherMeasurements> tx_buffer{TX_BUFFER_SIZE};
SerialLoggingBackend serial_logging{LogLevel::INFO};
MqttLoggingBackend mqtt_logging{LogLevel::INFO, mqttclient, TOPIC_LOGGING};

using AdcMeasurements = std::array<float, 8>;
AdcMeasurements getAdcMeasurements(const AdcConfig &adc_config)
{
    AdcMeasurements adc_measurements{};
    for (std::size_t i = 0U; i < adc_measurements.size(); ++i)
    {
        // Skip unused channels, see comment at adc_config
        if (adc_config.voltage_divider_factor[i] == 0.0F)
        {
            continue;
        }
        // TODO: check if the following assumption is portable to all Arduino platforms
        const int analog_val = analogRead(A0 + i);
        const float adc_voltage = analog_val * (adc_config.v_ref / static_cast<float>(adc_config.num_samples));
        adc_measurements[i] = adc_voltage / adc_config.voltage_divider_factor[i];
    }
    return adc_measurements;
}

bool initBme280Sensor(Adafruit_BME280 &bme280_sensor)
{
    const bool sensor_found = bme_sensor.begin(0x77, &Wire);
    if (sensor_found)
    {
        bme_sensor.setSampling(Adafruit_BME280::MODE_FORCED,
                               Adafruit_BME280::SAMPLING_X4, // temperature
                               Adafruit_BME280::SAMPLING_X1, // pressure
                               Adafruit_BME280::SAMPLING_X4, // humidity
                               Adafruit_BME280::FILTER_X4,   // IIR filter
                               Adafruit_BME280::STANDBY_MS_20);
    }
    else
    {
        Logger::get().logError(
            "Couldn't find a valid BME280 sensor, check wiring, address, sensor ID! SensorID was: 0x%x",
            bme_sensor.sensorID());
        //  ID of 0xFF probably means a bad address, a BMP 180 or BMP 085
        //  ID of 0x56-0x58 represents a BMP 280
        //  ID of 0x60 represents a BME 280
        //  ID of 0x61 represents a BME 680
    }
    return sensor_found;
}

bool initializeWeatherSensor(DHT &dht_sensor, Adafruit_BME280 &bme280_sensor, WeatherSensor weather_sensor_type)
{
    // init weather sensor of choice
    bool sensor_found = false;
    if (weather_sensor_type == WeatherSensor::DHT22)
    {
        dht_sensor.begin();
        sensor_found = true;
    }
    else if (weather_sensor_type == WeatherSensor::BME280)
    {
        sensor_found = initBme280Sensor(bme280_sensor);
    }
    else
    {
        sensor_found = false;
        Logger::get().logError("No weather sensor was chosen in config!!!");
    }

    return sensor_found;
}

WeatherMeasurements takeMeasurements(DHT &dht, RTCZero &rtc)
{
    // Reading temperature or humidity takes about 250 milliseconds!
    // Sensor readings may also be up to 2 seconds 'old' (its a very slow sensor)
    const float humidity = dht.readHumidity();
    const float temp_c = dht.readTemperature();
    const auto adc_measurements = getAdcMeasurements(adc_config);

    WeatherMeasurements measurements{.timestamp = rtc.getEpoch(),
                                     .is_valid = false,
                                     .temp_c = temp_c,
                                     .humidity = humidity,
                                     .pressue_hpa = PRESSURE_SEALEVEL_HPA,
                                     .heat_index = dht.computeHeatIndex(temp_c, humidity, false),
                                     .pv_voltage = adc_measurements[0],
                                     .supply_voltage = adc_measurements[1]};
    measurements.is_valid = areMeasurementsPlausible(measurements);

    return measurements;
}

WeatherMeasurements takeMeasurements(Adafruit_BME280 &bme_sensor, RTCZero &rtc)
{
    const bool read_sensor_success = bme_sensor.takeForcedMeasurement();
    const float temp_c = bme_sensor.readTemperature();
    const float pressure_pha = bme_sensor.readPressure() / 100.0F;
    const float humidity = bme_sensor.readHumidity();
    const auto adc_measurements = getAdcMeasurements(adc_config);

    WeatherMeasurements measurements{.timestamp = rtc.getEpoch(),
                                     .is_valid = false,
                                     .temp_c = temp_c,
                                     .humidity = humidity,
                                     .pressue_hpa = pressure_pha,
                                     .heat_index = dht.computeHeatIndex(temp_c, humidity, false),
                                     .pv_voltage = adc_measurements[0],
                                     .supply_voltage = adc_measurements[1]};
    measurements.is_valid = read_sensor_success && areMeasurementsPlausible(measurements);

    if (!measurements.is_valid)
    {
        // Try to recover the sensor (e.g. after an I2C glitch) for the next sampling cycle.
        // If this fails, it is retried in the next cycle instead of stopping the weather station.
        initBme280Sensor(bme_sensor);
    }

    return measurements;
}

void updateRtcFromNtp(NTPClient &ntp_client, RTCZero &rtc)
{
    static bool is_rtc_set{false};

    if (!ntp_client.forceUpdate())
    {
        Logger::get().logWarning("Failed to get time from NTP server");
        return;
    }

    const auto epoch_update_from_ntp_s{ntp_client.getEpochTime()};
    const auto epoch_time_rtc_s{rtc.getEpoch()};
    const auto time_diff_s{static_cast<int32_t>(epoch_update_from_ntp_s) - static_cast<int32_t>(epoch_time_rtc_s)};
    rtc.setEpoch(epoch_update_from_ntp_s);

    if (!is_rtc_set)
    {
        Logger::get().logInfo("RTC time was set from NTP server");
        is_rtc_set = true;
    }
    else if (static_cast<uint32_t>(abs(time_diff_s)) > MAX_NTP_RTC_TIMEDIFF_S)
    {
        Logger::get().logWarning("NTP time (%lu) significantly differs from RTC time (%lu)", epoch_update_from_ntp_s,
                                 epoch_time_rtc_s);
    }
    else
    {
        Logger::get().logDebug("RTC time was updated from NTP server, corrected by %ld s", time_diff_s);
    }
}

void samplingTask()
{
    WeatherMeasurements current_measurements;
    if (WEATHER_SENSOR == WeatherSensor::DHT22)
    {
        current_measurements = takeMeasurements(dht, rtc);
    }
    else
    {
        current_measurements = takeMeasurements(bme_sensor, rtc);
    }

    if (current_measurements.is_valid)
    {
        tx_buffer.push(current_measurements);
        if (PRINT_MEASUREMENTS)
        {
            print(rtc, UTC_TO_CET_OFFSET_H);
            print(current_measurements);
        }
    }
    else
    {
        Logger::get().logError("Failed to read a valid measurement from weather sensor!");
    }
}

void networkConnectionTask()
{
    if (!isConnectedToWiFi(WiFi))
    {
        Logger::get().logWarning(wifiStatusToString(WiFi.status()));
        connectToWiFi(WiFi, wifi_config);
    }
    watchdog::feed();

    bool connection_established{mqttclient.connected()};
    if (!connection_established)
    {
        Logger::get().logWarning(mqttErrorCodeToString(mqttclient.connectError()));
        connection_established = connectToMqttBroker(mqttclient, mqtt_config);
    }
    else
    {
        // call poll() regularly to allow the library to send MQTT keep alives which
        // avoids being disconnected by the broker
        mqttclient.poll();
    }
}

Scheduler<unsigned long> network_connection_task{BUSY_LOOP_DELAY_MS, millis, networkConnectionTask};
Scheduler<unsigned long> sampling_task{SAMPLING_TASK_INTERVAL_MS, millis, samplingTask};

// Sends the buffered measurements and syncs the RTC on every NTP_SYNC_EVERY_NTH_MQTT_TRANSMISSION-th call
void mqttSenderTask()
{
    sendWeatherMeasurements(mqttclient, TOPIC_MEASUREMENTS, tx_buffer);

    static uint32_t transmission_count{0U};
    if ((++transmission_count % NTP_SYNC_EVERY_NTH_MQTT_TRANSMISSION == 0U) && isConnectedToWiFi(WiFi))
    {
        updateRtcFromNtp(ntp_client, rtc);
    }
}
Scheduler<unsigned long> mqtt_sender_task{DATA_TRANSMISSION_TASK_INTERVAL_MS, millis, mqttSenderTask};

// Logs uptime and memory usage hourly, to spot memory leaks or heap fragmentation in the MQTT logs
void heartbeatTask()
{
    // Sum up the elapsed time instead of using millis() directly, which wraps around after 49 days
    static uint64_t uptime_ms{0U};
    static uint32_t last_ms{0U};
    const uint32_t now_ms = millis();
    uptime_ms += now_ms - last_ms;
    last_ms = now_ms;
    const uint32_t uptime_min = static_cast<uint32_t>(uptime_ms / 60000U);

    const MemoryStats memory = getMemoryStats();
    Logger::get().logInfo("Uptime %luh %02lumin, RAM free %lu, heap used %lu, heap gaps %lu", uptime_min / 60U,
                          uptime_min % 60U, memory.unallocated_bytes, memory.heap_used_bytes, memory.heap_free_bytes);
}
Scheduler<unsigned long> heartbeat_task{HEARTBEAT_TASK_INTERVAL_MS, millis, heartbeatTask};

///////////////////////////////////////////////////////////////////////////////////////////
//
// Setup function - This routine runs once when you press reset
//
///////////////////////////////////////////////////////////////////////////////////////////

void setup()
{
    watchdog::enable(WATCHDOG_TIMEOUT_MS);
    Serial.begin(SERIAL_BAUDRATE);

    if (ENABLE_WAIT_FOR_CONNECTED_TERMINAL)
    {
        while (!Serial)
        {
            watchdog::feed();
            delay(BUSY_LOOP_DELAY_MS);
        }
    }

    rtc.begin();

    Logger::get().setLoggingBackends({&serial_logging, &mqtt_logging});
    Logger::get().setTimeFunction([]() { return rtc.getEpoch(); });
    Logger::get().logInfo("Booting, last reset cause: %s", watchdog::getResetCause());

    // Configure ADC
    analogReadResolution(adc_config.adc_bit_resolution);
    analogReference(AR_DEFAULT);

    // Configure weather sensor
    const bool sensor_initialized = initializeWeatherSensor(dht, bme_sensor, WEATHER_SENSOR);
    if (!sensor_initialized)
    {
        Logger::get().logError("Weather sensor could not be initialized, retrying while sampling");
    }

#if defined(WIFI_HAS_FEED_WATCHDOG_FUNC)
    // WiFi.begin() can block for up to 50 s, let it signal that it is still alive
    WiFi.setFeedWatchdogFunc(watchdog::feed);
#endif
    mqttclient.setConnectionTimeout(MQTT_CONNECTION_TIMEOUT_MS);

    connectToWiFi(WiFi, wifi_config);
    ntp_client.begin();
    watchdog::feed();
    connectToMqttBroker(mqttclient, mqtt_config);
    updateRtcFromNtp(ntp_client, rtc);
    heartbeatTask();
}

///////////////////////////////////////////////////////////////////////////////////////////
//
// Main loop
//
///////////////////////////////////////////////////////////////////////////////////////////

void loop()
{
    watchdog::feed();

    // Wifi & MQTT connection task - freerunning
    bool connection_established_before{mqttclient.connected()};
    network_connection_task.executeIfReady();
    if (!connection_established_before && mqttclient.connected())
    {
        mqtt_sender_task.extendCurrentInterval(MQTT_MSG_SEND_DELAY_MS);
    }

    // Measurement sampling task
    sampling_task.executeIfReady();

    sampling_task.setInterval(mqttclient.connected()
                                  ? SAMPLING_TASK_INTERVAL_MS
                                  : SAMPLING_TASK_SLOWDOWN_FACTOR_WHILE_DISCONNECTED * SAMPLING_TASK_INTERVAL_MS);

    // MQTT sender task
    mqtt_sender_task.executeIfReady();

    heartbeat_task.executeIfReady();

    // Every loop iteration talks to the WiFi module over SPI (mqttclient.connected(), poll(), ...),
    // so don't spin at full speed
    delay(BUSY_LOOP_DELAY_MS);
}
