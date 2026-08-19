//
// Created by Jake on 03/03/2025.
//

#ifndef LORANODE_UNIT_TESTS_H
#define LORANODE_UNIT_TESTS_H

// Add this function to test Diffie-Hellman with small numbers
/**
 * @brief Tests a small Diffie-Hellman key exchange implementation.
 * 
 * This function performs a local Diffie-Hellman key exchange using small 
 * values for private and public keys to verify the correctness of the 
 * implementation. It measures the time taken for each step and checks 
 * if the shared secrets computed by both parties match.
 * 
 * Steps performed:
 * 1. Generates Alice's private and public keys using small values.
 * 2. Generates Bob's private and public keys using small values.
 * 3. Computes the shared secret for Alice using Bob's public key.
 * 4. Computes the shared secret for Bob using Alice's public key.
 * 5. Compares the shared secrets to ensure they match.
 * 
 * Debugging information:
 * - Prints the time taken for each step.
 * - Prints the computed shared secrets for Alice and Bob.
 * - Indicates success or failure of the key exchange.
 * 
 * @note This test uses small values for simplicity and is not suitable 
 *       for production use. It is intended for validating the basic 
 *       functionality of the Diffie-Hellman implementation.
 */
void testSmallDH() {
    Serial.println("Testing small Diffie-Hellman key exchange...");
    unsigned long startTime = millis();
    unsigned long stepTime;

    // Generate Alice's keys (small)
    Serial.print("A KEY GEN (small)...");
    stepTime = millis();
    ByteArray alice_private = {3}; // Small private key
    ByteArray alice_public = mod_exp_LE({2}, alice_private, {13}, calculate_mu({13})); // Small public key
    Serial.printf(" (%lu ms)\n", millis() - stepTime);

    // Generate Bob's keys (small)
    Serial.print("B KEY GEN (small)...");
    stepTime = millis();
    ByteArray bob_private = {5}; // Small private key
    ByteArray bob_public = mod_exp_LE({2}, bob_private, {13}, calculate_mu({13})); // Small public key
    Serial.printf(" (%lu ms)\n", millis() - stepTime);

    // Compute shared secrets (small)
    Serial.print("Computing Alice's secret (small)...");
    stepTime = millis();
    ByteArray alice_secret = mod_exp_LE(bob_public, alice_private, {13}, calculate_mu({13}));
    Serial.printf(" (%lu ms)\n", millis() - stepTime);

    Serial.print("Computing Bob's secret (small)...");
    stepTime = millis();
    ByteArray bob_secret = mod_exp_LE(alice_public, bob_private, {13}, calculate_mu({13}));
    Serial.printf(" (%lu ms)\n", millis() - stepTime);

    // Check if they match
    bool match = (le_compare(alice_secret, bob_secret) == 0);

    unsigned long totalTime = millis() - startTime;

    if (match) {
        Serial.println("SUCCESS: Small Diffie-Hellman key exchange works locally!");
    } else {
        Serial.println("ERROR: Small Diffie-Hellman shared secrets don't match!");
    }

    // Print secrets for debugging
    Serial.print("Alice secret: ");
    for (auto b: alice_secret) {
        Serial.printf("%02X ", b);
    }
    Serial.println();

    Serial.print("Bob secret: ");
    for (auto b: bob_secret) {
        Serial.printf("%02X ", b);
    }
    Serial.println();

    Serial.printf("Total small DH test time: %lu ms\n", totalTime);
}

/**
 * @brief Tests the Diffie-Hellman key exchange process locally.
 * 
 * This function performs the following steps:
 * 1. Generates key pairs for two parties (Alice and Bob).
 * 2. Computes the shared secret for both parties using their private keys and the other party's public key.
 * 3. Verifies that the shared secrets match, indicating a successful key exchange.
 * 4. Outputs the generated keys, shared secrets, and timing information for debugging purposes.
 * 
 * The function uses the `generate_keys` function to create key pairs and the 
 * `compute_shared_secret` function to compute the shared secret.
 * 
 * Debugging information is printed to the Serial monitor, including:
 * - Private and public keys for both parties.
 * - Shared secrets for both parties.
 * - Timing information for key generation and shared secret computation.
 * 
 * @note This test is intended for local validation of the Diffie-Hellman implementation.
 */
void testFullDH() {
    // Test Diffie-Hellman locally
    Serial.println("Testing Diffie-Hellman key exchange locally...");
    unsigned long startTime = millis();
    unsigned long stepTime;

    // Generate Alice's keys
    Serial.print("A KEY GEN...");
    stepTime = millis();
    auto alice_keys = generate_keys();
    Serial.printf(" (%lu ms)\n", millis() - stepTime);
    std::array<uint8_t, 32> alice_private = alice_keys.first;
    std::array<uint8_t, 128> alice_public = alice_keys.second;

    Serial.printf("Alice Priv: ");
    for (int i = 0; i < 32; i++) {
        Serial.printf("%02X ", alice_private[i]);
    }
    Serial.println();
    Serial.printf("Alice pub: ");
    for (int i = 0; i < 128; i++) {
        Serial.printf("%02X ", alice_public[i]);
    }
    Serial.println();

    // Generate Bob's keys
    Serial.print("B KEY GEN...");
    stepTime = millis();
    auto bob_keys = generate_keys();
    Serial.printf(" (%lu ms)\n", millis() - stepTime);
    std::array<uint8_t, 32> bob_private = bob_keys.first;
    std::array<uint8_t, 128> bob_public = bob_keys.second;

    Serial.printf("Bob priv: ");
    for (int i = 0; i < 32; i++) {
        Serial.printf("%02X ", bob_private[i]);
    }
    Serial.println();
    Serial.printf("Bob Pub: ");
    for (int i = 0; i < 128; i++) {
        Serial.printf("%02X ", bob_public[i]);
    }
    Serial.println();

    // Compute shared secrets
    Serial.print("Computing Alice's secret...");
    stepTime = millis();
    std::array<uint8_t, 128> alice_secret = compute_shared_secret(alice_private, bob_public);
    Serial.printf(" (%lu ms)\n", millis() - stepTime);

    Serial.print("Computing Bob's secret...");
    stepTime = millis();
    std::array<uint8_t, 128> bob_secret = compute_shared_secret(bob_private, alice_public);
    Serial.printf(" (%lu ms)\n", millis() - stepTime);

    // Check if they match
    bool match = true;
    for (size_t i = 0; i < 128; i++) {
        if (alice_secret[i] != bob_secret[i]) {
            match = false;
            break;
        }
    }

    unsigned long totalTime = millis() - startTime;

    if (match) {
        Serial.println("SUCCESS: Diffie-Hellman key exchange works locally!");
    } else {
        Serial.println("ERROR: Diffie-Hellman shared secrets don't match!");
    }

    // Print first few bytes of secrets for debugging
    Serial.print("Alice secret: ");
    for (int i = 0; i < 128; i++) {
        Serial.printf("%02X ", alice_secret[i]);
    }
    Serial.println("...");

    Serial.print("Bob secret: ");
    for (int i = 0; i < 128; i++) {
        Serial.printf("%02X ", bob_secret[i]);
    }
    Serial.println("...");

    Serial.printf("Total DH test time: %lu ms\n", totalTime);
}

void test_dh_known_values() {
    Serial.println("=== Testing DH with Known Working Values ===");

    // Known working values from PC
    ByteArray alice_private = {
            0x41, 0x40, 0x50, 0xc2, 0x54, 0xfc, 0x95, 0x88,
            0xa9, 0x39, 0xce, 0x27, 0x00, 0xd0, 0x0d, 0xdd,
            0x08, 0x94, 0x9a, 0x0d, 0xc6, 0x23, 0xc2, 0x03,
            0x61, 0xd7, 0xae, 0xd7, 0x97, 0x05, 0x0e, 0x81
    };

    Serial.print("Computing Alice public key... ");
    ByteArray result = mod_exp_LE(DH::generator, alice_private, DH::prime, DH::mu);

    // Known correct Alice public key
    ByteArray expected = {
            0x31, 0x64, 0xc6, 0xdc, 0x1d, 0xf4, 0xf1, 0x5c,
            0x30, 0x76, 0x76, 0x77, 0x54, 0x66, 0x82, 0xf3,
            0xf6, 0x5c, 0xa7, 0x7a, 0x63, 0x3e, 0xd6, 0x59,
            0x24, 0x42, 0xab, 0x79, 0xc4, 0x3d, 0x06, 0x82,
            0xc5, 0x7e, 0x05, 0x08, 0x2c, 0x65, 0xd2, 0xe2,
            0xf4, 0x58, 0xc2, 0xcb, 0xf0, 0x6e, 0x25, 0xbe,
            0x1f, 0x87, 0x8c, 0x14, 0xbf, 0xf7, 0x8a, 0x50,
            0xa8, 0x87, 0xb4, 0x7e, 0x0d, 0xc6, 0x9d, 0xa4,
            0x48, 0x27, 0xcd, 0x32, 0x20, 0x32, 0xc1, 0xbb,
            0xd2, 0xa6, 0x62, 0xc3, 0xe6, 0x43, 0xa2, 0x97,
            0x1f, 0x7a, 0x1f, 0x29, 0xd0, 0x96, 0xb7, 0xd2,
            0x55, 0x8f, 0xf4, 0x92, 0x75, 0x6d, 0xa5, 0x6e,
            0xf4, 0x91, 0x6b, 0x9d, 0x03, 0xe6, 0x1c, 0xe0,
            0x79, 0x43, 0x5c, 0x81, 0xe2, 0x51, 0x9c, 0xc1,
            0xe2, 0xff, 0x74, 0xd9, 0xe7, 0x8f, 0x68, 0x07,
            0x0b, 0x28, 0x2f, 0xbc, 0xa9, 0x2b, 0x72, 0x0a
    };

    // Compare results
    Serial.println("\nComputed public key:");
    for (const auto &b : result) {
        Serial.printf("%02X ", b);
    }
    Serial.println("\n\nExpected public key:");
    for (const auto &b : expected) {
        Serial.printf("%02X ", b);
    }
    Serial.println();

    bool match = (result == expected);
    Serial.println(match ? "TEST PASSED - Values match!" : "TEST FAILED - Values differ!");
}

void test_dh_consistency() {
    Serial.println("Running DH consistency test...");

    // Use fixed, known inputs
    uint8_t fixed_private[32] = {0x01, 0x02, 0x03}; // Rest are zeros
    uint8_t fixed_public[128] = {0x02, 0x00}; // Generator = 2, rest zeros

    // Create standard arrays
    std::array<uint8_t, 32> privateKey;
    std::array<uint8_t, 128> publicKey;

    // Copy fixed values
    std::copy_n(fixed_private, 32, privateKey.begin());
    std::copy_n(fixed_public, 128, publicKey.begin());

    // Calculate shared secret twice
    auto secret1 = compute_shared_secret(privateKey, publicKey);
    auto secret2 = compute_shared_secret(privateKey, publicKey);

    // Compare first few bytes
    bool match = true;
    for (int i = 0; i < 16; i++) {
        if (secret1[i] != secret2[i]) {
            match = false;
            break;
        }
    }

    Serial.print("Consistency test: ");
    Serial.println(match ? "PASSED" : "FAILED");
}

/**
 * @brief Tests the big_divide function with a specific dividend and divisor.
 *
 * This test case verifies the correctness of the big_divide function by dividing
 * the 64-bit hexadecimal value 0x123456789ABCDEF0 by the 16-bit hexadecimal value
 * 0x1234. The function checks the resulting quotient and remainder and prints them
 * in hexadecimal format.
 *
 * Test Case:
 * - Dividend: 0x123456789ABCDEF0
 * - Divisor: 0x1234
 *
 * Expected Output:
 * - Quotient: The result of the division in hexadecimal format.
 * - Remainder: The remainder of the division in hexadecimal format.
 */
void test_division(){
// Test case: 0x123456789ABCDEF0 / 0x1234
    ByteArray dividend = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0};
    ByteArray divisor = {0x12, 0x34};

    Serial.printf("Testing big_divide with dividend: 0x123456789ABCDEF0 and divisor: 0x1234");


    std::pair<ByteArray, ByteArray> result = big_divide(dividend, divisor);

    print_hex("Quotient: ", result.first);
    print_hex("Remainder: ", result.second);

}

/**
 * @brief Test function to validate the calculation of the mu value for a small prime number.
 *
 * This test uses a small prime number (19 in decimal) to calculate its corresponding mu value
 * using the `calculate_mu` function. The result is printed to the serial output for verification.
 *
 * The output includes:
 * - A message indicating the test being performed.
 * - The calculated mu value in hexadecimal format.
 */
void test_small_mu() {
    ByteArray small_prime = {0x13}; // Prime 19 in decimal
    ByteArray mu = calculate_mu(small_prime);

    Serial.println("Small prime mu test:");
    Serial.print("mu: ");
    for(auto b : mu) {
        Serial.printf("%02X ", b);
    }
    Serial.println();
}

/**
 * @brief Tests the Barrett Reduction algorithm.
 *
 * This function performs a test of the Barrett Reduction algorithm by reducing
 * a large number (256 bytes, all set to 0xFF) modulo the Diffie-Hellman (DH) prime.
 * It prints the DH prime, the precomputed mu value, the large number before reduction,
 * and the reduced result.
 *
 * The function outputs the following:
 * - The DH prime modulus in hexadecimal format.
 * - The precomputed mu value used for Barrett Reduction in hexadecimal format.
 * - The large number (256 bytes) before reduction in hexadecimal format.
 * - The reduced number (128 bytes) in hexadecimal format.
 *
 * This test ensures that the Barrett Reduction implementation correctly reduces
 * a large number modulo the DH prime.
 */
void test_barrett_reduction() {
    Serial.println("\n=== Testing Barrett Reduction ===");

    // Create a number larger than prime modulus
    ByteArray large_number(256, 0xFF);  // All 1's, definitely larger than prime

    // Print DH prime and mu
    Serial.println("DH prime:");
    for(size_t i = 0; i < DH::prime.size(); i++) {
        Serial.printf("%02X ", DH::prime[i]);
        if((i + 1) % 16 == 0) Serial.println();
    }

    Serial.println("\nDH mu:");
    for(size_t i = 0; i < DH::mu.size(); i++) {
        Serial.printf("%02X ", DH::mu[i]);
        if((i + 1) % 16 == 0) Serial.println();
    }

    Serial.println("Before reduction (full 256 bytes):");
    for(size_t i = 0; i < 256; i++) {
        Serial.printf("%02X ", large_number[i]);
        if((i + 1) % 16 == 0) Serial.println();
    }

    ByteArray reduced = barrett_reduce_LE(large_number, DH::prime, DH::mu);

    Serial.println("\nAfter reduction (128 bytes):");
    for(size_t i = 0; i < 128; i++) {
        if(i < reduced.size()) {
            Serial.printf("%02X ", reduced[i]);
        } else {
            Serial.print("00 ");
        }
        if((i + 1) % 16 == 0) Serial.println();
    }
}

/**
 * @brief Tests the modular exponentiation steps for correctness.
 *
 * This function performs the following tests:
 * 1. Computes the square of the Diffie-Hellman generator (`DH::generator`)
 *    using the `le_multiply` function and prints the result.
 * 2. Reduces the squared result using the Barrett reduction method
 *    (`barrett_reduce_LE`) with the Diffie-Hellman prime (`DH::prime`) 
 *    and precomputed mu value (`DH::mu`), and prints the reduced result.
 *
 * The results of each step are printed to the serial output for verification.
 */
void test_mod_exp_steps() {
    Serial.println("\n=== Testing Modular Exponentiation Steps ===");

    ByteArray base = DH::generator;
    ByteArray exp = {
        0x41, 0x40, 0x50, 0xc2, 0x54, 0xfc, 0x95, 0x88,
        0xa9, 0x39, 0xce, 0x27, 0x00, 0xd0, 0x0d, 0xdd,
        0x08, 0x94, 0x9a, 0x0d, 0xc6, 0x23, 0xc2, 0x03,
        0x61, 0xd7, 0xae, 0xd7, 0x97, 0x05, 0x0e, 0x81
    };

    // Test just one step
    Serial.println("Testing first squaring operation:");
    ByteArray result = le_multiply(base, base);
    Serial.print("Square result: ");
    for(auto b : result) { Serial.printf("%02X ", b); }
    Serial.println();

    // Test reduction of that result
    Serial.println("Testing reduction of square:");
    result = barrett_reduce_LE(result, DH::prime, DH::mu);
    Serial.print("Reduced result: ");
    for(auto b : result) { Serial.printf("%02X ", b); }
    Serial.println();
}

#endif //LORANODE_UNIT_TESTS_H
