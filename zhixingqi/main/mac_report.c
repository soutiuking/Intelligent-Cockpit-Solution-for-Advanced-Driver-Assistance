#include <stdio.h>

#include "esp_err.h"
#include "esp_mac.h"

/* Print the station MAC used by ESP-NOW without altering actuator startup. */
static void __attribute__((constructor)) report_actuator_mac(void)
{
    uint8_t mac[6] = {0};
    esp_err_t err = esp_read_mac(mac, ESP_MAC_WIFI_STA);

    if (err == ESP_OK) {
        printf("\n[MAC_DISCOVERY] ACTUATOR STA MAC: "
               "%02X:%02X:%02X:%02X:%02X:%02X\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        printf("\n[MAC_DISCOVERY] ACTUATOR MAC READ FAILED: %s\n",
               esp_err_to_name(err));
    }
}
