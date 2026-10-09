// Вкладки и привязки устройств в NVS — формат совместим с Arduino Preferences
// старого хаба (namespace "qhub"): putBool=u8, putString=str, putInt=i32.
#include <string.h>
#include "nvs.h"
#include "esp_log.h"
#include "hub.h"

static const char *TAG = "settings";
#define NS "qhub"

// "light/room0" -> "light-room0", не длиннее 15 символов (как в TestHub)
static void nvs_key_of(const char *key, char out[16])
{
    strncpy(out, key, 15);
    out[15] = '\0';
    for (char *p = out; *p; p++) if (*p == '/') *p = '-';
}

void settings_load(void)
{
    nvs_handle_t h;
    bool any = false;
    memset(g_tabs, 0, sizeof(g_tabs));
    if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
        for (int t = 0; t < HUB_MAX_TABS; t++) {
            char ku[6], kl[6], kp[6];
            snprintf(ku, sizeof(ku), "t%du", t);
            snprintf(kl, sizeof(kl), "t%dl", t);
            snprintf(kp, sizeof(kp), "t%dp", t);
            uint8_t used = 0;
            nvs_get_u8(h, ku, &used);
            g_tabs[t].used = used;
            size_t n = sizeof(g_tabs[t].label);
            if (nvs_get_str(h, kl, g_tabs[t].label, &n) != ESP_OK) g_tabs[t].label[0] = '\0';
            n = sizeof(g_tabs[t].power_key);
            if (nvs_get_str(h, kp, g_tabs[t].power_key, &n) != ESP_OK) g_tabs[t].power_key[0] = '\0';
            if (used) any = true;
        }
        nvs_close(h);
    }
    if (!any) {
        g_tabs[0].used = true;
        strcpy(g_tabs[0].label, "Silent Hill");
        strcpy(g_tabs[0].power_key, "power/main");
        g_tabs[1].used = true;
        strcpy(g_tabs[1].label, "Chronomant");
    }
    for (int t = 0; t < HUB_MAX_TABS; t++)
        if (g_tabs[t].used) ESP_LOGI(TAG, "вкладка %d: '%s' power='%s'", t, g_tabs[t].label, g_tabs[t].power_key);
}

void settings_load_device_tab(hub_device_t *d)
{
    nvs_handle_t h;
    char k[16];
    nvs_key_of(d->key, k);
    d->tab_index = -1;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) return;
    int32_t v;
    if (nvs_get_i32(h, k, &v) == ESP_OK) d->tab_index = (int8_t)v;
    nvs_close(h);
    ESP_LOGI(TAG, "%s -> вкладка %d", d->key, d->tab_index);
}

void settings_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open RW не удался");
        return;
    }
    for (int t = 0; t < HUB_MAX_TABS; t++) {
        char ku[6], kl[6], kp[6];
        snprintf(ku, sizeof(ku), "t%du", t);
        snprintf(kl, sizeof(kl), "t%dl", t);
        snprintf(kp, sizeof(kp), "t%dp", t);
        nvs_set_u8(h, ku, g_tabs[t].used);
        nvs_set_str(h, kl, g_tabs[t].label);
        nvs_set_str(h, kp, g_tabs[t].power_key);
    }
    for (int i = 0; i < HUB_MAX_DEVICES; i++) {
        if (!g_devices[i].used) continue;
        char k[16];
        nvs_key_of(g_devices[i].key, k);
        nvs_set_i32(h, k, g_devices[i].tab_index);
    }
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "настройки сохранены");
}
