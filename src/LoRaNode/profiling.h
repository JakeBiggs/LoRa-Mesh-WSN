//
// Created by Jake on 06/03/2025.
//

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_pm.h"
#include "esp_heap_caps.h"

static const int SAMPLE_PERIOD_US = 1000;  // 1ms between samples
static volatile bool sampling_active = false;
using ByteArray = std::vector<uint8_t>;

// Function to measure execution time
/**
 * @brief Measures the execution time of a given function.
 * 
 * @param func The function to measure.
 * @return The execution time in microseconds.
 */
int64_t measure_time(std::function<void()> func) {
    int64_t start = esp_timer_get_time();
    func();
    int64_t end = esp_timer_get_time();
    return end - start;
}

// Function to measure heap memory
/**
 * @brief Prints memory usage statistics to the Serial monitor.
 */
void print_memory_stats() {
    size_t peak_usage = ESP.getHeapSize() - ESP.getMinFreeHeap();
    Serial.printf("MEMORY,%u\n", peak_usage);

    /*
    Serial.printf("\nHeap Memory Stats:\n");
    Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
    Serial.printf("Minimum free heap: %d bytes\n", ESP.getMinFreeHeap());
    Serial.printf("Maximum alloc heap: %d bytes\n", ESP.getMaxAllocHeap());

    // Detailed memory info
    multi_heap_info_t info;
    heap_caps_get_info(&info, MALLOC_CAP_INTERNAL);
    Serial.printf("Total allocated: %d bytes\n", info.total_allocated_bytes);
    Serial.printf("Total free: %d bytes\n", info.total_free_bytes);
    */
}

/**
 * @brief Measures the entropy of a given byte array.
 * 
 * @param data The byte array to measure entropy for.
 * @return The entropy value in bits.
 */
float measure_entropy(const ByteArray& data) {
    std::array<int, 256> freq = {0};
    for (uint8_t byte : data) {
        freq[byte]++;
    }

    float entropy = 0;
    for (int count : freq) {
        if (count > 0) {
            float p = static_cast<float>(count) / data.size();
            entropy -= p * log2(p);
        }
    }
    return entropy;
}

/**
 * @brief Profiles the security by generating keys and measuring entropy.
 */
void profile_security() {
    auto [priv, pub] = generate_keys();
    float priv_entropy = measure_entropy(ByteArray(priv.begin(), priv.end()));
    Serial.printf("Private key entropy: %.2f bits\n", priv_entropy);
}

/**
 * @brief Profiles the Diffie-Hellman key exchange process.
 * 
 * @param num_runs The number of runs to perform for profiling.
 */
void profile_diffie_hellman(int num_runs = 1) {
    for (int run = 0; run <= num_runs; run++) {
        Serial.println("START_RUN");

        delay(10);

        Serial.println("START_KEYGEN");
        auto keys = generate_keys();
        const auto& [priv, pub] = keys;

        Serial.println("START_SECRET");
        uint32_t start = millis();
        uint64_t cycles_start = ESP.getCycleCount();

        compute_shared_secret(priv, pub);

        uint64_t cycles_taken = ESP.getCycleCount() - cycles_start;
        Serial.printf("SECRET_TIME,%u\n", millis() - start);
        Serial.printf("CYCLES,%llu\n", cycles_taken);

        print_memory_stats();
        Serial.printf("ENTROPY,%.2f\n", measure_entropy(ByteArray(priv.begin(), priv.end())));
        Serial.println("END_RUN");

        delay(100);
    }
}
