#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "regex.h"
#include "esp_mac.h"    // For esp_read_mac (MACSTR, MAC2STR )
#include <math.h>       // 新增：用於 pow 和 sqrt 等數學函式

static void calculate_position(void);

/*#define DEFAULT_SCAN_LIST_SIZE CONFIG_EXAMPLE_SCAN_LIST_SIZE*/
#define DEFAULT_SCAN_LIST_SIZE 10
#define SCAN_INTERVAL_SECONDS  0.5 // 掃描間隔時間，單位為秒
#define TX_POWER -20.0f     // 新增：AP 發射功率 (dBm)，預設值，可依實際 AP 調整
#define PATH_LOSS_N 2.0f    // 新增：路徑損失指數 (室內通常 2-4)，可調整

typedef struct {
    uint8_t bssid[6];
    float filtered_rssi;
    bool is_initialized;
    // 新增：儲存座標資訊 [2]
    float x;
    float y;    
} target_ap_t;

target_ap_t my_aps[10]; // 預留最多追蹤 10 個 AP
int selected_count = 0; // 記錄使用者實際選取的數量


#ifdef CONFIG_EXAMPLE_USE_SCAN_CHANNEL_BITMAP
#define USE_CHANNEL_BITMAP 1
#define CHANNEL_LIST_SIZE 3
static uint8_t channel_list[CHANNEL_LIST_SIZE] = {1, 6, 11};
#endif /*CONFIG_EXAMPLE_USE_SCAN_CHANNEL_BITMAP*/

static const char *TAG = "scan";

#ifdef USE_CHANNEL_BITMAP
static void array_2_channel_bitmap(const uint8_t channel_list[], const uint8_t channel_list_size, wifi_scan_config_t *scan_config) {

    for(uint8_t i = 0; i < channel_list_size; i++) {
        uint8_t channel = channel_list[i];
        scan_config->channel_bitmap.ghz_2_channels |= (1 << channel);
    }
}
#endif /*USE_CHANNEL_BITMAP*/

/* Initialize Wi-Fi */
static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    assert(sta_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

}


/* Initialize Wi-Fi as sta and set scan method */
static void wifi_scan(void)
{

    /*uint16_t number = DEFAULT_SCAN_LIST_SIZE;
    wifi_ap_record_t ap_info[DEFAULT_SCAN_LIST_SIZE];*/

    uint16_t number = 20;
    static wifi_ap_record_t ap_info[20];
    uint16_t ap_count = 0;
    memset(ap_info, 0, sizeof(ap_info));

#ifdef USE_CHANNEL_BITMAP
    wifi_scan_config_t *scan_config = (wifi_scan_config_t *)calloc(1,sizeof(wifi_scan_config_t));
    if (!scan_config) {
        ESP_LOGE(TAG, "Memory Allocation for scan config failed!");
        return;
    }
    array_2_channel_bitmap(channel_list, CHANNEL_LIST_SIZE, scan_config);
    esp_wifi_scan_start(scan_config, true);
    free(scan_config);

#else
    esp_wifi_scan_start(NULL, true);
#endif /*USE_CHANNEL_BITMAP*/

    ESP_LOGI(TAG, "Max AP number ap_info can hold = %u", number);
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&ap_count));
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&number, ap_info));
    ESP_LOGI(TAG, "Total APs scanned = %u, actual AP number ap_info holds = %u", ap_count, number);

    int valid_ap_count = 0;  // 新增：計算有效 AP 數量

    for (int i = 0; i < number; i++) {
    for (int j = 0; j < selected_count; j++) {  // 實際選用數量        
        if (memcmp(ap_info[i].bssid, my_aps[j].bssid, 6) == 0) {
            float current_rssi = (float)ap_info[i].rssi;
            
            if (!my_aps[j].is_initialized) {
                my_aps[j].filtered_rssi = current_rssi;
                my_aps[j].is_initialized = true;
            } else {
                // 執行加權平均濾波 [3]
                float beta = 0.7; // 權重因子
                my_aps[j].filtered_rssi = (beta * current_rssi) + ((1 - beta) * my_aps[j].filtered_rssi);
            }
            ESP_LOGI(TAG, "AP[%2d] SSID: %-32s | Current RSSI: %7.2f | Filtered RSSI: %7.2f | Location (%.1f,%.1f)", 
                 j, 
                 ap_info[i].ssid, 
                 current_rssi, 
                 my_aps[j].filtered_rssi,
                 my_aps[j].x,
                 my_aps[j].y);
            valid_ap_count++;  // 新增：計數有效 AP
        }
        }
    }

    // 新增：如果有效 AP >= 3，計算位置
    if (valid_ap_count >= 3) {
        calculate_position();
    } else {
        ESP_LOGW(TAG, "有效 AP 數量 %d < 3，無法進行定位", valid_ap_count);
    }
}

// 新增：定位計算函式
static void calculate_position(void)
{
    float d[3], x[3], y[3];
    int idx = 0;

    for (int i = 0; i < selected_count && idx < 3; i++) {
        if (my_aps[i].is_initialized) {
            d[idx] = powf(10.0f, (TX_POWER - my_aps[i].filtered_rssi) / (10.0f * PATH_LOSS_N));
            x[idx] = my_aps[i].x;
            y[idx] = my_aps[i].y;
            idx++;
        }
    }

    if (idx < 3) {
        ESP_LOGW(TAG, "有效 AP 不足 3 個，無法定位");
        return;
    }

    float A = 2.0f * (x[1] - x[0]);
    float B = 2.0f * (y[1] - y[0]);
    float C = d[0]*d[0] - d[1]*d[1] - x[0]*x[0] + x[1]*x[1] - y[0]*y[0] + y[1]*y[1];
    float D = 2.0f * (x[2] - x[1]);
    float E = 2.0f * (y[2] - y[1]);
    float F = d[1]*d[1] - d[2]*d[2] - x[1]*x[1] + x[2]*x[2] - y[1]*y[1] + y[2]*y[2];

    float denom = A * E - D * B;
    if (fabsf(denom) < 1e-6f) {
        ESP_LOGE(TAG, "AP 座標共線，無法計算位置");
        return;
    }

    float pos_x = (C * E - F * B) / denom;
    float pos_y = (C * D - F * A) / denom;

    ESP_LOGI(TAG, "估計裝置位置: (%.2f, %.2f)", pos_x, pos_y);
}

void app_main(void)
{
    // Initialize NVS
    // --- 1. 初始化部分 (只執行一次) ---
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK( ret );

    wifi_init();    // 初始化 Wi-Fi 驅動 (只執行一次)

    // --- 2. 新增：互動式設定邏輯 ---
    ESP_LOGI(TAG, "執行初次全環境掃描以建立選單...");
    uint16_t ap_count = 20;
    static wifi_ap_record_t temp_records[20];
    esp_wifi_scan_start(NULL, true); // 執行一次完整掃描
    esp_wifi_scan_get_ap_records(&ap_count, temp_records);

    // 印出列表讓使用者看
    // 1. 先印出表格標頭 (Header)
    printf("\n%-3s | %-30s | %-17s | %3s | %-4s\n", "AP", "SSID", "BSSID", "CH", "RSSI");
    printf("----------------------------------------------------------------------\n");

    // 2. 迴圈印出 AP 資訊
    for (int i = 0; i < ap_count; i++) {
    printf("%3d | %-30s | " MACSTR " | %2d | %4d\n",
           i,                                      // AP 索引 [1]
           (char *)temp_records[i].ssid,           // SSID [1]
           MAC2STR(temp_records[i].bssid),         // BSSID [1]
           temp_records[i].primary,                // 頻道 (Channel)
           temp_records[i].rssi);                  // RSSI [1]
    }
    printf("----------------------------------------------------------------------\n");

    // --- 階段二：互動選擇 ---
    selected_count = 0;
    printf("請輸入您想追蹤的 AP 數量: ");
    fflush(stdout); // 強制輸出提示文字

    // 簡單的阻塞等待邏輯（需要包含 "esp_console.h" 或確保 VFS 開啟）
    while (scanf("%d", &selected_count) != 1) {
    vTaskDelay(pdMS_TO_TICKS(100)); // 如果沒讀到，就稍微等待
    }
  
    for (int i = 0; i < selected_count; i++) {
        int idx = -1;
        printf("請輸入第 %d 個要追蹤的 AP 索引: ", i + 1);
        fflush(stdout); // 強制輸出提示文字
while (scanf(" %d", &idx) != 1) {
        int c;
        while ((c = getchar()) != '\n' && c != EOF); // 清除錯誤輸入
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    if (idx >= 0 && idx < ap_count) {
        memcpy(my_aps[i].bssid, temp_records[idx].bssid, 6);
        my_aps[i].is_initialized = false;
        printf("已選定: %s\n", temp_records[idx].ssid);

        // --- 修正後的座標輸入部分 ---
        // 先把之前的換行符號清乾淨
        int c;
        while ((c = getchar()) != '\n' && c != EOF);

        printf("請輸入該 AP 的座標 (X,Y): ");
        fflush(stdout);

        // 使用一個明確的迴圈來等待輸入
        while (1) {
            // 使用 %f,%f 讀取，去掉格式字串尾部的空格以避免掃描掛起
            int ret = scanf("%f,%f", &my_aps[i].x, &my_aps[i].y);
            
            if (ret == 2) {
                // 成功讀取到兩個 float
                printf("已設定座標: (%.1f, %.1f)\n", my_aps[i].x, my_aps[i].y);
                break; 
            } else if (ret == 0 || ret == EOF) {
                // 如果 ret 為 0 代表格式不符，EOF 代表暫時沒資料
                if (ret == 0) {
                    printf("格式錯誤，請重新輸入 (例如 3.5,1): ");
                    fflush(stdout);
                    // 清除殘餘的錯誤字串
                    while ((c = getchar()) != '\n' && c != EOF);
                }
                vTaskDelay(pdMS_TO_TICKS(100)); // 必須延遲以餵看門狗
            }
        }
    } else {
        printf("索引無效，請選擇 0-%d 之間的數字。\n", ap_count - 1);
        i--; 
    }
}


    // --- 3. 持續掃描迴圈 ---
    while (1) {
        ESP_LOGI(TAG, "開始針對選定目標進行濾波採樣...");

    wifi_scan(); // 執行掃描與顯示資訊

        ESP_LOGI(TAG, "掃描結束，%f 秒後進行下一輪掃描\n", SCAN_INTERVAL_SECONDS);
        vTaskDelay(pdMS_TO_TICKS(SCAN_INTERVAL_SECONDS * 1000)); 
    }
}