#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <string.h>
#include <dirent.h>
#include "esp_vfs_fat.h"
#include "driver/sdspi_host.h"
#include "sdmmc_cmd.h"
#include "esp_timer.h"

// SD Card SPI Configuration
#define SD_MISO 44
#define SD_SCLK 43
#define SD_MOSI 2
#define SD_CS   1
#define MOUNT_POINT "/sdcard"

// ECG SPI Configuration (SPI3_HOST)
#define ECG_MISO 13
#define ECG_MOSI 11
#define ECG_SCLK 12
#define ECG_CS   10
#define DRDY_PIN 9
#define START_PIN 14
#define PWDN_PIN 3
#define RESET_PIN 21

// ADS1298R Commands & Register Addresses
#define SDATAC_CMD  0x11
#define RDATAC_CMD  0x10
#define RDATA_CMD   0x12
#define WREG_CMD    0x40

#define ID_REG     0x00
#define CONFIG1_REG 0x01
#define CONFIG2_REG 0x02
#define CONFIG3_REG 0x03
#define LOFF_REG    0x04
#define CH1SET_REG  0x05
#define CH2SET_REG  0x06
#define CH3SET_REG  0x07
#define CH4SET_REG  0x08
#define CH5SET_REG  0x09
#define CH6SET_REG  0x0A
#define CH7SET_REG  0x0B
#define CH8SET_REG  0x0C
#define RLD_SENSP_REG 0x0D
#define RLD_SENSN_REG 0x0E
#define LOFF_SENSP_REG 0x0F
#define LOFF_SENSN_REG 0x10
#define LOFF_FLIP_REG 0x11
#define GPIO_REG     0x14
#define PACE_REG     0x15
#define RESP_REG     0x16
#define CONFIG4_REG  0x17
#define WCT1_REG     0x18
#define WCT2_REG     0x19
#define FRAME_SIZE 27

// File Configuration
#define ECG_FILENAME_PREFIX "ECG_"
#define FILE_EXTENSION ".txt"

// Constants for data conversion
#define BASE_FACTOR (2400000.0f / 8388607.0f)  // µV per LSB for gain=1
static const float CHANNEL_GAIN[9] = {6.0f, 4.0f, 6.0f, 6.0f, 6.0f, 6.0f, 6.0f, 6.0f, 6.0f};

// Buffer configuration
#define SAMPLING_RATE 500    // Samples per second
#define BUFFER_SECONDS 10    // Buffer 10 seconds of data
#define SAMPLES_PER_BUFFER (SAMPLING_RATE * BUFFER_SECONDS)
#define BUFFER_SIZE (SAMPLES_PER_BUFFER * 9)  // 9 values per sample (timestamp + 8 channels)

static const char *TAG = "ECG_SD";
spi_device_handle_t spi;

// Global buffer and state variables
static float *ecg_buffer = NULL;
static int buffer_index = 0;
static int64_t last_write_time = 0;
static const int64_t WRITE_INTERVAL_MS = 10000; // 10 seconds in ms

// ------------------------ SD CARD FUNCTIONS ------------------------

void mount_sd() {
    ESP_LOGI(TAG, "Initializing SD card");

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;

    spi_bus_config_t bus_cfg = {
        .mosi_io_num = SD_MOSI,
        .miso_io_num = SD_MISO,
        .sclk_io_num = SD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SDSPI_DEFAULT_DMA));

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = SD_CS;
    slot_config.host_id = SPI2_HOST;

    sdmmc_card_t* card;
    ESP_ERROR_CHECK(esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &card));
    ESP_LOGI(TAG, "SD card mounted successfully");
}

int get_next_file_index() {
    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) return 0;

    int max_index = 0;
    struct dirent *entry;
    while ((entry = readdir(dir))) {
        if (entry->d_type == DT_REG && 
            strncmp(entry->d_name, ECG_FILENAME_PREFIX, strlen(ECG_FILENAME_PREFIX)) == 0) {
            int num = atoi(entry->d_name + strlen(ECG_FILENAME_PREFIX));
            if (num > max_index) max_index = num;
        }
    }
    closedir(dir);
    return max_index + 1;
}

void write_buffer_to_file(const char *path, float *buffer, int num_samples) {
    FILE *f = fopen(path, "a");
    if (!f) {
        ESP_LOGE(TAG, "Failed to open file for writing buffer");
        return;
    }

    for (int i = 0; i < num_samples; i++) {
        for (int j = 0; j < 9; j++) {
            if (j < 8) {
                fprintf(f, "%.2f,", buffer[i*9 + j]);
            } else {
                fprintf(f, "%.2f\n", buffer[i*9 + j]);
            }
        }
    }
    fclose(f);
    ESP_LOGI(TAG, "Wrote %d samples to SD card", num_samples);
}

// ------------------------ ECG SPI FUNCTIONS ------------------------

void spi_transfer(uint8_t cmd) {
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = &cmd
    };
    ESP_ERROR_CHECK(spi_device_transmit(spi, &t));
}

void send_command(uint8_t cmd) {
    gpio_set_level(ECG_CS, 0);
    spi_transfer(cmd);
    gpio_set_level(ECG_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(1));
}

void stop_continuous_read() {
    uint8_t cmd = SDATAC_CMD;
    gpio_set_level(ECG_CS, 0);
    esp_rom_delay_us(4);
    spi_transfer(cmd);
    esp_rom_delay_us(4);
    gpio_set_level(ECG_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(4));
}

void read_device_id() {
    uint8_t id = 0;
    gpio_set_level(ECG_CS, 0);
    esp_rom_delay_us(4);

    uint8_t cmd1 = 0x20 | ID_REG;
    spi_transfer(cmd1);
    spi_transfer(0x00);

    spi_transaction_t t = {
        .length = 8,
        .rxlength = 8,
        .rx_buffer = &id,
        .tx_buffer = &(uint8_t){0x00}
    };
    ESP_ERROR_CHECK(spi_device_transmit(spi, &t));
    gpio_set_level(ECG_CS, 1);
    printf("ADS1298R ID Register Value: 0x%02X\n", id);
}

void write_registers(uint8_t start_addr, const uint8_t *values, uint8_t num_regs) {
    uint8_t buffer[2 + num_regs];
    buffer[0] = WREG_CMD | start_addr;
    buffer[1] = num_regs - 1;
    memcpy(&buffer[2], values, num_regs);

    gpio_set_level(ECG_CS, 0);
    spi_transaction_t t = {
        .length = 8 * (2 + num_regs),
        .tx_buffer = buffer
    };
    ESP_ERROR_CHECK(spi_device_transmit(spi, &t));
    gpio_set_level(ECG_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(1));
}

void init_ads1298r() {
    ESP_LOGI(TAG, "Resetting ADS1298R...");
    gpio_set_level(RESET_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    send_command(SDATAC_CMD);

    uint8_t batch1[] = {
        0x86,   // CONFIG1: 500 SPS, internal clock output (0xC2)
        0x02,   // CONFIG2: Default (0x10)
        0xCC,   // CONFIG3: Internal reference, RLD powered (0x2C)
        0x00,   // LOFF: Lead-off detection enabled (0x03)
        0x10,   // CH1SET: Gain=6, normal input (Respiration)
        0x10,   // CH2SET: Gain=6, normal input
        0x00,   // CH3SET: Gain=6, normal input
        0x00,   // CH4SET: Gain=6, normal input
        0x00,   // CH5SET: Gain=6, normal input
        0x00,   // CH6SET: Gain=6, normal input
        0x00,   // CH7SET: Gain=6, normal input
        0x00,   // CH8SET: Gain=6, normal input
        0x00,   // RLD_SENSP: Default (0x00)
        0x00,   // RLD_SENSN: Default (0x00)
        0x00,   // LOFF_SENSP: All positive leads enabled (0xFF)
        0x00,    // LOFF_SENSN: CH1 negative enabled (0x02)
    };
    write_registers(CONFIG1_REG, batch1, sizeof(batch1));

    uint8_t batch2[] = {
        0x0F,   // GPIO: Default (0x00)
        0x00,   // PACE: Disabled (0x00)
        0xF2,   // RESP: Respiration enabled, internal mode (0x8A) 0xF2 for 112.5 phase which is good
        0x20,   // CONFIG4: Respiration freq 64kHz (0x00)
        0x0B,   // WCT1: Disabled (0x00)
        0xD4    // WCT2: Disabled (0x00)
    };
    write_registers(GPIO_REG, batch2, sizeof(batch2));

    send_command(RDATAC_CMD);
    ESP_LOGI(TAG, "ADS1298R initialized for ECG+Respiration");
}

void read_ecg_frame(float *ecg_data) {
    uint8_t dataFrame[FRAME_SIZE] = {0};
    uint8_t dummy_tx[FRAME_SIZE] = {0};

    gpio_set_level(ECG_CS, 0);
    spi_transfer(RDATA_CMD);

    spi_transaction_t t = {
        .length = 8 * FRAME_SIZE,
        .tx_buffer = dummy_tx,
        .rx_buffer = dataFrame
    };
    ESP_ERROR_CHECK(spi_device_transmit(spi, &t));
    gpio_set_level(ECG_CS, 1);

    ecg_data[0] = (float)(esp_timer_get_time() / 1000); // ms timestamp

    for (int ch = 1; ch < 9; ch++) {
        int offset = ch*3;
        int32_t raw = (dataFrame[offset] << 16) | (dataFrame[offset + 1] << 8) | dataFrame[offset + 2];
        if (raw & 0x00800000) raw |= 0xFF000000;  // Sign extend
        ecg_data[ch] = raw * (BASE_FACTOR / CHANNEL_GAIN[ch]);
    }
}

// ------------------------ BUFFER MANAGEMENT ------------------------

void flush_buffer(const char *filename) {
    if (buffer_index > 0) {
        int num_samples = buffer_index / 9;
        write_buffer_to_file(filename, ecg_buffer, num_samples);
        buffer_index = 0;
        last_write_time = esp_timer_get_time();
    }
}

// ------------------------ MAIN ------------------------

void app_main() {
    mount_sd();

    char filename[64];
    snprintf(filename, sizeof(filename), "%s/" ECG_FILENAME_PREFIX "%04d" FILE_EXTENSION,
             MOUNT_POINT, get_next_file_index());
    ESP_LOGI(TAG, "Creating ECG file: %s", filename);

    const char *headers = "Timestamp,Ch1,Ch2,Ch3,Ch4,Ch5,Ch6,Ch7,Ch8\n";
    FILE *f = fopen(filename, "w");
    if (f) {
        fputs(headers, f);
        fclose(f);
    }

    // Allocate ECG buffer
    ecg_buffer = (float *)malloc(BUFFER_SIZE * sizeof(float));
    if (!ecg_buffer) {
        ESP_LOGE(TAG, "Failed to allocate ECG buffer!");
        return;
    }
    buffer_index = 0;
    last_write_time = esp_timer_get_time();

    // GPIO setup
    gpio_set_direction(ECG_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(ECG_CS, 1);
    gpio_set_direction(DRDY_PIN, GPIO_MODE_INPUT);
    gpio_set_direction(START_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(PWDN_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RESET_PIN, GPIO_MODE_OUTPUT);

    // Reset the chip
    gpio_set_level(RESET_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(RESET_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    // Initialize control pins
    gpio_set_level(START_PIN, 1);
    gpio_set_level(PWDN_PIN, 1);

    // ECG SPI setup
    spi_bus_config_t buscfg = {
        .mosi_io_num = ECG_MOSI,
        .miso_io_num = ECG_MISO,
        .sclk_io_num = ECG_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FRAME_SIZE
    };
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1 * 1000 * 1000,
        .mode = 1,
        .spics_io_num = -1,
        .queue_size = 1,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &devcfg, &spi));
    vTaskDelay(pdMS_TO_TICKS(100));
    init_ads1298r();

    while (1) {
        if (gpio_get_level(DRDY_PIN) == 0) {
            // Read ECG frame into buffer
            if (buffer_index + 9 <= BUFFER_SIZE) {
                read_ecg_frame(&ecg_buffer[buffer_index]);
                buffer_index += 9;
            } else {
                // Buffer full - write immediately
                flush_buffer(filename);
                read_ecg_frame(ecg_buffer);
                buffer_index = 9;
            }

            // Check if it's time to write to SD card
            int64_t current_time = esp_timer_get_time();
            if (current_time - last_write_time >= WRITE_INTERVAL_MS * 1000) {
                flush_buffer(filename);
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(1)); // Reduce CPU usage
        }
    }
    
    // Cleanup (not normally reached)
    free(ecg_buffer);
}
