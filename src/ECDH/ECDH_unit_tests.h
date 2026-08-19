#include "ECC.h"
/**
  * @brief Test the ECDH implementation using the known test vector.
  */
void test_ECDH() {
    // Test vector:
    std::string scalar_hex = "a546e36bf0527c9d3b16154b82465edd62144c0ac1fc5a18506a2244ba449ac4";
    std::string u_hex = "e6db6867583030db3594c1a424b15f7c726624ec26b3353b10a903a6d0ab1c4c";
    std::string expected_hex = "c3da55379de9c6908e94ea4df28d084f32eccf03491c71f754b4075577a28552";
    
    auto scalar = hex_to_bytes(scalar_hex);
    auto u = hex_to_bytes(u_hex);
    
    std::array<uint8_t, 32> result{};
    scalar_mult(result.data(), scalar.data(), u.data());
    
    Serial.print("Input Scalar:       "); Serial.println(scalar_hex.c_str());
    Serial.print("Input u-coordinate: "); Serial.println(u_hex.c_str());
    Serial.print("Expected Output:    "); Serial.println(expected_hex.c_str());
    Serial.print("Computed Output:    "); Serial.println(bytes_to_hex(result).c_str());
    
    // Compare hex strings instead of raw memory
    bool matches = (bytes_to_hex(result) == expected_hex);
    Serial.println(matches ? "Test passed!" : "Test failed.");
}
 
 /**
 * @brief Diagnostic test for ECDH implementation to find the divergence point.
 */
void debug_ECDH() {
    // Use the same test vector as before
    std::string scalar_hex = "a546e36bf0527c9d3b16154b82465edd62144c0ac1fc5a18506a2244ba449ac4";
    std::string u_hex = "e6db6867583030db3594c1a424b15f7c726624ec26b3353b10a903a6d0ab1c4c";
    std::string expected_hex = "c3da55379de9c6908e94ea4df28d084f32eccf03491c71f754b4075577a28552";
    
    Serial.println("\n====== ECDH DIAGNOSTIC TEST ======");
    
    // Convert inputs to byte arrays
    auto scalar = hex_to_bytes(scalar_hex);
    auto u = hex_to_bytes(u_hex);
    auto expected = hex_to_bytes(expected_hex);
    
    Serial.println("Test vector loaded successfully.");
    
    // Step 1: Check byte conversion logic
    Serial.println("\n== Testing hex_to_bytes conversion ==");
    Serial.print("Input scalar first 4 bytes: ");
    for (int i = 0; i < 4; i++) {
        Serial.print(scalar[i], HEX); Serial.print(" ");
    }
    Serial.println();
    
    // Step 2: Test modular arithmetic on simple values
    Serial.println("\n== Testing basic field operations ==");
    uint8_t one[32] = {0}, two[32] = {0}, result[32] = {0};
    one[0] = 1;
    two[0] = 2;
    
    add_mod_p(result, one, one);
    Serial.print("1 + 1 = ");
    Serial.println(result[0]);
    
    mul_mod_p(result, two, two);
    Serial.print("2 * 2 = ");
    Serial.println(result[0]);
    
    // Step 3: Test modular inversion
    Serial.println("\n== Testing modular inversion ==");
    uint8_t inv[32] = {0};
    two[0] = 2;
    mod_inv(inv, two);
    Serial.print("inv(2) first byte: ");
    Serial.println(inv[0], HEX);
    
    mul_mod_p(result, two, inv);
    Serial.print("2 * inv(2) = ");
    Serial.println(result[0]);
    
    // Step 4: Trace scalar multiplication steps
    Serial.println("\n== Tracing scalar multiplication ==");
    
    // Initialize variables as in scalar_mult
    uint8_t x1[32], x2[32], z2[32], x3[32], z3[32], z2_inv[32];
    copy32(x1, u.data());
    std::memset(x2, 0, 32); x2[0] = 1;
    std::memset(z2, 0, 32);
    copy32(x3, u.data());
    std::memset(z3, 0, 32); z3[0] = 1;
    
    // Print initial values
    Serial.println("Initial values:");
    Serial.print("x1: "); for(int i=0; i<4; i++) { Serial.print(x1[i], HEX); Serial.print(" "); } Serial.println();
    Serial.print("x2: "); for(int i=0; i<4; i++) { Serial.print(x2[i], HEX); Serial.print(" "); } Serial.println();
    Serial.print("z2: "); for(int i=0; i<4; i++) { Serial.print(z2[i], HEX); Serial.print(" "); } Serial.println();
    
    // Run first few iterations and last few iterations
    bool swap = false;
    Serial.println("\nRunning first 2 iterations:");
    
    for (int i = 254; i >= 253; i--) {
        bool k_t = (scalar.data()[i / 8] >> (i % 8)) & 1;
        Serial.print("Iteration "); Serial.print(254-i); Serial.print(", bit value: "); Serial.println(k_t);
        
        swap ^= k_t;
        cswap(x2, x3, swap);
        cswap(z2, z3, swap);
        swap = k_t;
        
        uint8_t A[32], B[32], C[32], D[32], DA[32], CB[32];
        add_mod_p(A, x2, z2);  // A = x2 + z2
        sub_mod_p(B, x2, z2);  // B = x2 - z2
        
        Serial.print("A (x2+z2): "); for(int i=0; i<4; i++) { Serial.print(A[i], HEX); Serial.print(" "); } Serial.println();
        Serial.print("B (x2-z2): "); for(int i=0; i<4; i++) { Serial.print(B[i], HEX); Serial.print(" "); } Serial.println();
        
        // Continue with the iteration...
        add_mod_p(C, x3, z3);
        sub_mod_p(D, x3, z3);
        mul_mod_p(DA, D, A);
        mul_mod_p(CB, C, B);
        
        Serial.print("DA: "); for(int i=0; i<4; i++) { Serial.print(DA[i], HEX); Serial.print(" "); } Serial.println();
        Serial.print("CB: "); for(int i=0; i<4; i++) { Serial.print(CB[i], HEX); Serial.print(" "); } Serial.println();
        
        // Finish the iteration following the same steps as in scalar_mult...
        add_mod_p(A, DA, CB);
        mul_mod_p(x3, A, A);
        sub_mod_p(B, DA, CB);
        mul_mod_p(B, B, B);
        mul_mod_p(z3, x1, B);
        add_mod_p(A, x2, z2);
        mul_mod_p(A, A, A);
        sub_mod_p(B, x2, z2);
        mul_mod_p(B, B, B);
        sub_mod_p(D, A, B);
        {
            uint8_t E[32];
            copy32(E, D);
            uint8_t t[32];
            uint8_t a24_bytes[32] = {0};
            a24_bytes[0] = A24 & 0xFF;
            a24_bytes[1] = (A24 >> 8) & 0xFF;
            a24_bytes[2] = (A24 >> 16) & 0xFF;
            a24_bytes[3] = (A24 >> 24) & 0xFF;
            mul_mod_p(t, a24_bytes, E);
            add_mod_p(t, A, t);
            mul_mod_p(z2, E, t);
        }
        mul_mod_p(x2, A, B);
    }
    
    // After first 2 iterations, show intermediate state
    Serial.println("\nAfter 2 iterations:");
    Serial.print("x2: "); for(int i=0; i<8; i++) { Serial.print(x2[i], HEX); Serial.print(" "); } Serial.println();
    Serial.print("z2: "); for(int i=0; i<8; i++) { Serial.print(z2[i], HEX); Serial.print(" "); } Serial.println();
    
    // Run the full algorithm and check
    Serial.println("\n== Running full scalar multiplication ==");
    std::array<uint8_t, 32> full_result{};
    scalar_mult(full_result.data(), scalar.data(), u.data());
    
    Serial.println("\n== Final Result Comparison ==");
    Serial.print("Expected: ");
    for(size_t i=0; i<32; i++) { Serial.print(expected[i], HEX); }
    Serial.println();
    
    Serial.print("Computed: ");
    for(size_t i=0; i<32; i++) { Serial.print(full_result[i], HEX); }
    Serial.println();
    
    // Test endianness - the results might be in wrong byte order
    Serial.println("\n== Testing for Endianness Issues ==");
    Serial.print("Computed (reverse): ");
    for(size_t i=0; i<32; i++) { Serial.print(full_result[31-i], HEX); }
    Serial.println();
    
    // Check limbs conversion
    uint32_t limbs[8];
    bytes_to_limbs(full_result.data(), limbs);
    Serial.println("\n== Limbs representation ==");
    for(int i=0; i<8; i++) { 
        Serial.print("Limb ");
        Serial.print(i);
        Serial.print(": ");
        Serial.println(limbs[i], HEX); 
    }
    
    Serial.println("====== DIAGNOSTIC TEST COMPLETE ======");
}

/**
 * @brief Tests the modular inversion function with simple values.
 */
void test_mod_inv() {
    Serial.println("\n==== Testing Modular Inversion ====");
    
    // Test with value 2
    uint8_t two[32] = {0};
    two[0] = 2;
    
    uint8_t inv[32] = {0};
    mod_inv(inv, two);
    
    Serial.print("inv(2) = ");
    for(int i = 0; i < 8; i++) {
        if(inv[i] < 16) Serial.print("0");
        Serial.print(inv[i], HEX);
    }
    Serial.println();
    
    // Check if 2 * inv(2) = 1 mod p
    uint8_t product[32] = {0};
    mul_mod_p(product, two, inv);
    
    Serial.print("2 * inv(2) = ");
    for(int i = 0; i < 8; i++) {
        if(product[i] < 16) Serial.print("0");
        Serial.print(product[i], HEX);
    }
    Serial.println();
    
    if(product[0] == 1 && product[1] == 0) {
        Serial.println("PASS: 2 * inv(2) = 1");
    } else {
        Serial.println("FAIL: 2 * inv(2) != 1");
    }
    
    Serial.println("===============================");
}
void test_basepoint_mult() {
    // Just test scalar multiplication with the base point 9
    std::array<uint8_t, 32> private_key = {9};
    std::array<uint8_t, 32> public_key;
    
    // Apply X25519 clamping to the private key
    clamp_private_key(private_key.data());
    
    // Perform the scalar multiplication
    scalar_mult(public_key.data(), private_key.data(), BASE_POINT);
    
    Serial.println("Base point scalar multiplication test:");
    Serial.print("Private key (9, clamped): ");
    print_bytes(private_key);
    Serial.print("Public key result: ");
    print_bytes(public_key);
}

void test_rfc7748_basepoint() {
    // Test vector from RFC7748 Section 5.2
    std::string alice_private = "77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a";
    std::string expected_public = "8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a";
    
    auto private_key = hex_to_bytes(alice_private);
    std::array<uint8_t, 32> public_key;
    
    // Print the first few bytes of the private key for verification
    Serial.print("Private key (first 4 bytes): ");
    for (int i = 0; i < 4; i++) {
        Serial.print(private_key[i], HEX);
        Serial.print(" ");
    }
    Serial.println();
    
    scalar_mult(public_key.data(), private_key.data(), BASE_POINT);
    
    Serial.println("RFC7748 Base Point Test:");
    Serial.print("Expected: "); Serial.println(expected_public.c_str());
    Serial.print("Computed: "); Serial.println(bytes_to_hex(public_key).c_str());
    
    // Compare string representations instead of raw byte arrays
    bool matches = (bytes_to_hex(public_key) == expected_public);
    Serial.println(matches ? "PASS!" : "FAIL!");
}

void test_byte_conversion() {
    Serial.println("\n==== Testing Byte Conversion ====");
    
    // Test vector from RFC7748
    std::string hex = "8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a";
    
    // Convert to bytes and back
    auto bytes = hex_to_bytes(hex);
    std::string converted = bytes_to_hex(bytes);
    
    Serial.print("Original: "); Serial.println(hex.c_str());
    Serial.print("Converted: "); Serial.println(converted.c_str());
    
    Serial.println(hex == converted ? "MATCH" : "MISMATCH");
    Serial.println("==================================");
}

void test_x25519_suite() {
    Serial.println("\n===== X25519 Test Suite =====");
    
    // Test 1: RFC7748 Section 5.2 test vectors
    test_byte_conversion();
    test_rfc7748_basepoint();
    test_ECDH();
    
    Serial.println("\n=== Additional Test Vector ===");
    // Second test vector from RFC7748
    std::string scalar_1 = "a546e36bf0527c9d3b16154b82465edd62144c0ac1fc5a18506a2244ba449ac4";
    std::string u_1 = "e6db6867583030db3594c1a424b15f7c726624ec26b3353b10a903a6d0ab1c4c";
    std::string expected_1 = "c3da55379de9c6908e94ea4df28d084f32eccf03491c71f754b4075577a28552";
    
    auto scalar_bytes = hex_to_bytes(scalar_1);
    auto u_bytes = hex_to_bytes(u_1);
    std::array<uint8_t, 32> result;
    
    scalar_mult(result.data(), scalar_bytes.data(), u_bytes.data());
    
    Serial.print("Expected: "); Serial.println(expected_1.c_str());
    Serial.print("Computed: "); Serial.println(bytes_to_hex(result).c_str());
    Serial.println(bytes_to_hex(result) == expected_1 ? "PASS!" : "FAIL!");
    
    Serial.println("=============================");
}
void test_x25519_core() {
    Serial.println("\n===== Testing Core X25519 Operation =====");
    
    // RFC7748 test vectors
    uint8_t alice_private[32] = {0x77, 0x07, 0x6d, 0x0a, 0x73, 0x18, 0xa5, 0x7d,
                                0x3c, 0x16, 0xc1, 0x72, 0x51, 0xb2, 0x66, 0x45,
                                0xdf, 0x4c, 0x2f, 0x87, 0xeb, 0xc0, 0x99, 0x2a,
                                0xb1, 0x77, 0xfb, 0xa5, 0x1d, 0xb9, 0x2c, 0x2a};
    
    uint8_t output[32] = {0};
    scalar_mult(output, alice_private, BASE_POINT);
    
    Serial.print("Expected: 8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a\n");
    Serial.print("Actual:   ");
    for (int i = 31; i >= 0; i--) {
        if (output[i] < 16) Serial.print("0");
        Serial.print(output[i], HEX);
    }
    Serial.println("\n");
}

void test_practical_ecdh() {
    Serial.println("\n===== PRACTICAL ECDH TEST =====");
    
    // Generate two key pairs
    auto [alice_private, alice_public] = generate_keys();
    auto [bob_private, bob_public] = generate_keys();
    
    // Compute shared secrets from both sides
    auto alice_shared = compute_shared_secret(alice_private, bob_public);
    auto bob_shared = compute_shared_secret(bob_private, alice_public);
    
    // Print keys for verification
    Serial.println("Alice's public key:");
    print_bytes(alice_public);
    Serial.println("Bob's public key:");
    print_bytes(bob_public);
    
    // Print shared secrets
    Serial.println("Alice's computed shared secret:");
    print_bytes(alice_shared);
    Serial.println("Bob's computed shared secret:");
    print_bytes(bob_shared);
    
    // Direct byte-by-byte comparison
    bool match = true;
    for (int i = 0; i < 32; i++) {
        if (alice_shared[i] != bob_shared[i]) {
            match = false;
            Serial.print("Mismatch at byte ");
            Serial.print(i);
            Serial.print(": ");
            Serial.print(alice_shared[i], HEX);
            Serial.print(" vs ");
            Serial.println(bob_shared[i], HEX);
        }
    }
    
    Serial.println(match ? "SUCCESS: Shared secrets match!" : "FAILURE: Shared secrets don't match!");
    Serial.println("==============================");
}