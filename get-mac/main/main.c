#include <stdio.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MAC_PRINT_PERIOD_MS 2000U

static void print_espnow_mac(void)
{
    uint8_t mac[6] = {0};
    esp_err_t err = esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (err != ESP_OK) {
        printf("[GET-MAC] Failed to read Wi-Fi STA MAC: %s\r\n",
               esp_err_to_name(err));
        return;
    }

    printf("\r\n[GET-MAC] ESP-NOW Wi-Fi STA MAC\r\n");
    printf("[GET-MAC] Address : %02X:%02X:%02X:%02X:%02X:%02X\r\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    printf("[GET-MAC] C array : {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X}\r\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    fflush(stdout);
}

void app_main(void)
{
    printf("\r\n========================================\r\n");
    printf(" ESP-NOW MAC address reader\r\n");
    printf(" Serial monitor: 115200 baud, 8N1\r\n");
    printf(" Use the Wi-Fi STA MAC shown below.\r\n");
    printf("========================================\r\n");

    while (1) {
        print_espnow_mac();
        vTaskDelay(pdMS_TO_TICKS(MAC_PRINT_PERIOD_MS));
    }
}
