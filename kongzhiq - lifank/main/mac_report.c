#include <stdio.h>

#include "esp_err.h"
#include "esp_mac.h"

/* ESP-IDF 会在 app_main() 之前由主任务调用 C 构造函数。此处读取 ESP_MAC_WIFI_STA，
 * 输出的就是后续 ESP-NOW 使用的真实 Station MAC；采用构造函数是为了提供烧录现场
 * 诊断，而不向既有启动状态机插入额外分支或改变控制时序。 */
static void __attribute__((constructor)) report_controller_mac(void)
{
    uint8_t mac[6] = {0};
    esp_err_t err = esp_read_mac(mac, ESP_MAC_WIFI_STA);

    if (err == ESP_OK) {
        printf("\n[MAC_DISCOVERY] CONTROLLER STA MAC: "
               "%02X:%02X:%02X:%02X:%02X:%02X\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        printf("\n[MAC_DISCOVERY] CONTROLLER MAC READ FAILED: %s\n",
               esp_err_to_name(err));
    }
}
