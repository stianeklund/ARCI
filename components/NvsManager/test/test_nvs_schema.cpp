#include "NvsManager.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "unity.h"

namespace {

// Scratch namespace: the migration is run on a handle, so the real radio_state
// namespace on the test board is never touched.
constexpr const char *kScratchNamespace = "arci_mig_test";
constexpr const char *kRetiredKeys[] = {"transverter",   "tvr_offset_plus", "tvr_offset_hz",
                                        "drv_connector", "hf_linear_amp",   "vhf_linear_amp"};

nvs_handle_t openScratch()
{
    const esp_err_t init = nvs_flash_init();
    TEST_ASSERT_TRUE(init == ESP_OK || init == ESP_ERR_NVS_NO_FREE_PAGES || init == ESP_ERR_NVS_NEW_VERSION_FOUND);
    nvs_handle_t handle = 0;
    TEST_ASSERT_EQUAL(ESP_OK, nvs_open(kScratchNamespace, NVS_READWRITE, &handle));
    TEST_ASSERT_EQUAL(ESP_OK, nvs_erase_all(handle));
    return handle;
}

bool keyExists(const nvs_handle_t handle, const char *key)
{
    nvs_type_t type{};
    return nvs_find_key(handle, key, &type) == ESP_OK;
}

uint8_t storedVersion(const nvs_handle_t handle)
{
    uint8_t version = 0;
    return nvs_get_u8(handle, NvsManager::SCHEMA_VERSION_KEY, &version) == ESP_OK ? version : 0;
}

// Version 1 data (no schema_ver): the retired keys are erased, kept keys survive,
// and the new version is stored.
void test_nvs_schema_v1_erases_retired_keys()
{
    const nvs_handle_t handle = openScratch();
    nvs_set_u8(handle, "transverter", 1);
    nvs_set_u8(handle, "tvr_offset_plus", 1);
    nvs_set_u64(handle, "tvr_offset_hz", 116'000'000);
    nvs_set_i32(handle, "drv_connector", 0);
    nvs_set_i32(handle, "hf_linear_amp", 3);
    nvs_set_i32(handle, "vhf_linear_amp", 3);
    nvs_set_u16(handle, "atu_bands", 0x0005);
    nvs_set_u64(handle, "vfoA", 14'074'000);

    const esp_err_t err = NvsManager::migrateRadioStateSchema(handle);
    bool anyRetiredLeft = false;
    for (const char *key : kRetiredKeys) {
        anyRetiredLeft = anyRetiredLeft || keyExists(handle, key);
    }
    const bool keptAtu = keyExists(handle, "atu_bands");
    const bool keptVfo = keyExists(handle, "vfoA");
    const uint8_t version = storedVersion(handle);
    nvs_erase_all(handle);
    nvs_close(handle);

    TEST_ASSERT_EQUAL(ESP_OK, err);
    TEST_ASSERT_FALSE_MESSAGE(anyRetiredLeft, "all six retired keys must be erased");
    TEST_ASSERT_TRUE(keptAtu);
    TEST_ASSERT_TRUE(keptVfo);
    TEST_ASSERT_EQUAL_UINT8(NvsManager::RADIO_STATE_SCHEMA_VERSION, version);
}

// Empty namespace (first boot): nothing to erase, the version is stored.
void test_nvs_schema_fresh_namespace_gets_version()
{
    const nvs_handle_t handle = openScratch();
    const esp_err_t err = NvsManager::migrateRadioStateSchema(handle);
    const uint8_t version = storedVersion(handle);
    nvs_erase_all(handle);
    nvs_close(handle);

    TEST_ASSERT_EQUAL(ESP_OK, err);
    TEST_ASSERT_EQUAL_UINT8(NvsManager::RADIO_STATE_SCHEMA_VERSION, version);
}

// Already at the current version: the migration runs once, so a key with a retired
// name written later is left alone.
void test_nvs_schema_current_version_is_not_migrated_again()
{
    const nvs_handle_t handle = openScratch();
    nvs_set_u8(handle, NvsManager::SCHEMA_VERSION_KEY, NvsManager::RADIO_STATE_SCHEMA_VERSION);
    nvs_set_u8(handle, "transverter", 1);

    const esp_err_t err = NvsManager::migrateRadioStateSchema(handle);
    const bool untouched = keyExists(handle, "transverter");
    nvs_erase_all(handle);
    nvs_close(handle);

    TEST_ASSERT_EQUAL(ESP_OK, err);
    TEST_ASSERT_TRUE(untouched);
}

} // namespace

extern "C" void run_nvs_schema_tests(void)
{
    RUN_TEST(test_nvs_schema_v1_erases_retired_keys);
    RUN_TEST(test_nvs_schema_fresh_namespace_gets_version);
    RUN_TEST(test_nvs_schema_current_version_is_not_migrated_again);
}
