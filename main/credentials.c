#include <string.h>
#include <stdio.h>
#include "readers.h"
#include "nvs.h"

typedef struct { char uid[32][21]; } cards_t;

static esp_err_t read_cards(nvs_handle_t h, cards_t *cards)
{
    size_t n = sizeof *cards;
    esp_err_t err = nvs_get_blob(h, "cards", cards, &n);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err == ESP_OK && n != sizeof *cards) return ESP_ERR_INVALID_SIZE;
    return err;
}

static int find_card(const cards_t *cards, const char *uid)
{
    for (int i = 0; i < 32; ++i)
        if (strncmp(cards->uid[i], uid, 21) == 0) return i;
    return -1;
}

bool card_allowed(const char *uid)
{
    nvs_handle_t h;
    cards_t cards = {0};
    if (nvs_open("access", NVS_READONLY, &h) != ESP_OK) return false;
    bool ok = read_cards(h, &cards) == ESP_OK && find_card(&cards, uid) >= 0;
    nvs_close(h);
    return ok;
}

esp_err_t card_update(const char *uid, bool add)
{
    nvs_handle_t h;
    cards_t cards = {0};
    esp_err_t err = nvs_open("access", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = read_cards(h, &cards);
    if (err == ESP_OK) {
        int i = find_card(&cards, uid);
        if (add && i < 0) i = find_card(&cards, "");
        if (i < 0) err = add ? ESP_ERR_NO_MEM : ESP_ERR_NOT_FOUND;
        else {
            strlcpy(cards.uid[i], add ? uid : "", sizeof cards.uid[i]);
            err = nvs_set_blob(h, "cards", &cards, sizeof cards);
        }
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

bool finger_allowed(int id)
{
    char key[12];
    uint8_t value = 0;
    nvs_handle_t h;
    if (id < 1 || id > 99 || nvs_open("access", NVS_READONLY, &h) != ESP_OK) return false;
    snprintf(key, sizeof key, "fp%d", id);
    bool allowed = nvs_get_u8(h, key, &value) == ESP_OK && value == 1;
    nvs_close(h);
    return allowed;
}

esp_err_t finger_permission(int id, bool allow)
{
    char key[12];
    nvs_handle_t h;
    if (id < 1 || id > 99) return ESP_ERR_INVALID_ARG;
    snprintf(key, sizeof key, "fp%d", id);
    esp_err_t err = nvs_open("access", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = allow ? nvs_set_u8(h, key, 1) : nvs_erase_key(h, key);
    if (!allow && err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}
