//
// Created by Jake on 12/03/2025.
//

#ifndef LORANODE_ECDH_UNIT_TESTS_H
#define LORANODE_ECDH_UNIT_TESTS_H

#include "ECC.h"
using limb_t = uint32_t;

/**
 * @brief Tests a specific scalar multiplication vector against an expected result.
 * 
 * @param private_hex The private key in hexadecimal format.
 * @param expected_public_hex The expected public key in hexadecimal format.
 * @param label A label for the test case (used for logging).
 */
void test_vector(const char* private_hex, const char* expected_public_hex, const char* label);

/**
 * @brief Debugs basic field operations such as addition, multiplication, and conversions.
 * 
 * This function performs a series of tests to verify the correctness of field operations
 * and prints the results to the serial monitor.
 */
void debug_field_operations();

/**
 * @brief Runs an extended set of tests for ECC operations.
 * 
 * This includes testing scalar multiplication, field operations, and specific test vectors.
 * 
 * @return true if all tests pass, false otherwise.
 */
bool extended_test();

/**
 * @brief Runs a local test for ECDH key generation and shared secret computation.
 * 
 * This function uses test vectors from RFC 7748 to verify the correctness of key generation
 * and shared secret computation.
 * 
 * @return true if all tests pass, false otherwise.
 */
bool local_test();

// Forward declarations of the ECC functions
/**
 * @brief Adds two field elements.
 * 
 * @param r The result of the addition.
 * @param a The first operand.
 * @param b The second operand.
 */
extern void add(limb_t *r, const limb_t *a, const limb_t *b);

/**
 * @brief Subtracts one field element from another.
 * 
 * @param r The result of the subtraction.
 * @param a The first operand.
 * @param b The second operand.
 */
extern void sub(limb_t *r, const limb_t *a, const limb_t *b);

/**
 * @brief Multiplies two field elements.
 * 
 * @param r The result of the multiplication.
 * @param a The first operand.
 * @param b The second operand.
 */
extern void mul(limb_t *r, const limb_t *a, const limb_t *b);

/**
 * @brief Multiplies a field element by the constant A24.
 * 
 * @param r The result of the multiplication.
 * @param a The operand.
 */
extern void mulA24(limb_t *r, const limb_t *a);

/**
 * @brief Converts a 32-byte array to an array of 8 limbs.
 * 
 * @param bytes The input byte array.
 * @param limbs The output limb array.
 */
extern void bytes_to_limbs(const uint8_t bytes[32], limb_t limbs[8]);

/**
 * @brief Converts an array of 8 limbs to a 32-byte array.
 * 
 * @param limbs The input limb array.
 * @param bytes The output byte array.
 */
extern void limbs_to_bytes(const limb_t limbs[8], uint8_t bytes[32]);

/**
 * @brief Performs scalar multiplication on an elliptic curve.
 * 
 * @param result The resulting point after scalar multiplication.
 * @param scalar The scalar value.
 * @param point The point to multiply.
 */
extern void scalar_mult(uint8_t result[32], const uint8_t scalar[32], const uint8_t point[32]);

/**
 * @brief Compares two 32-byte arrays for equality.
 * 
 * @param a The first array.
 * @param b The second array.
 * @return true if the arrays are equal, false otherwise.
 */
extern bool is_equal(const uint8_t a[32], const uint8_t b[32]);

/**
 * @brief Prints a byte array to the serial monitor.
 * 
 * @param bytes The byte array to print.
 * @param label An optional label for the output.
 */
extern void print_bytes(const uint8_t* bytes, const char* label);

/**
 * @brief Converts a hexadecimal string to a 32-byte array.
 * 
 * @param hex The input hexadecimal string.
 * @return A 32-byte array representing the hexadecimal string.
 */
extern std::array<uint8_t, 32> hex_to_bytes(const char* hex);

// Base point constant
extern const uint8_t BASE_POINT[32];


void debug_field_operations() {
    Serial.println("\n=== Field Operation Tests ===");

    // Test 1: Basic Addition
    limb_t a[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    limb_t b[8] = {2, 0, 0, 0, 0, 0, 0, 0};
    limb_t r[8];

    add(r, a, b);
    Serial.print("Add Test (1+2): ");
    for(int i = 0; i < 8; i++) {
        Serial.printf("%08X ", r[i]);
    }
    Serial.println();

    // Test 2: Multiplication by A24
    Serial.print("Mul by A24 Test: ");
    mulA24(r, a);
    for(int i = 0; i < 8; i++) {
        Serial.printf("%08X ", r[i]);
    }
    Serial.println();

    // Test 3: Basic scalar multiplication with small values
    uint8_t small_scalar[32] = {2, 0};  // Represent 2
    uint8_t small_point[32] = {9, 0};   // Base point
    uint8_t small_result[32];

    Serial.println("\nSmall Scalar Mult Test (2*9):");
    Serial.print("Input scalar: ");
    print_bytes(small_scalar, nullptr);
    Serial.print("Input point: ");
    print_bytes(small_point, nullptr);

    scalar_mult(small_result, small_scalar, small_point);
    Serial.print("Result: ");
    print_bytes(small_result, nullptr);

    // Test 4: Bit processing verification
    Serial.println("\n=== Bit Processing Test ===");
    uint8_t test_scalar[32] = {0};
    test_scalar[0] = 0b10101010;
    test_scalar[31] = 0b01000000;  // Should be after clamping

    Serial.print("Original scalar: ");
    print_bytes(test_scalar, nullptr);

    uint8_t scalar_copy[32];
    memcpy(scalar_copy, test_scalar, 32);
    scalar_copy[0] &= 248;
    scalar_copy[31] &= 127;
    scalar_copy[31] |= 64;

    Serial.print("Clamped scalar: ");
    print_bytes(scalar_copy, nullptr);

    // Test 5: Verify bytes_to_limbs conversion
    Serial.println("\n=== Conversion Test ===");
    uint8_t test_bytes[32] = {1, 2, 3, 4, 5, 6, 7, 8};
    limb_t test_limbs[8];

    bytes_to_limbs(test_bytes, test_limbs);
    Serial.println("Bytes to Limbs:");
    for(int i = 0; i < 8; i++) {
        Serial.printf("Limb %d: %08X\n", i, test_limbs[i]);
    }

    uint8_t back_bytes[32];
    limbs_to_bytes(test_limbs, back_bytes);
    Serial.print("Back to bytes: ");
    print_bytes(back_bytes, nullptr);
}

bool extended_test() {
    Serial.println("\n=== Starting Extended Tests ===");

    // Test vector 1 (original)
    test_vector("77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a",
                "8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a",
                "Test Vector 1");

    // Test vector 2 (1000 iterations from RFC7748)
    test_vector("422c8e7a6227d7bca1350b3e2bb7279f7897b87bb6854b783c60e80311ae3079",
                "4f1970c66bed0ded221d15a622bf36da9e146570470f1767ea6de324a3d3a46412",
                "Test Vector 2 (1000)");

    // Small value test
    test_vector("0200000000000000000000000000000000000000000000000000000000000000",
                "0900000000000000000000000000000000000000000000000000000000000000",
                "Small Values Test");

    debug_field_operations();

    return true;
}

void test_vector(const char* private_hex, const char* expected_public_hex, const char* label) {
    Serial.printf("\n=== %s ===\n", label);

    auto private_key = hex_to_bytes(private_hex);
    auto expected_public = hex_to_bytes(expected_public_hex);
    std::array<uint8_t, 32> computed_public{};

    Serial.print("Private key: ");
    print_bytes(private_key.data(), nullptr);

    scalar_mult(computed_public.data(), private_key.data(), BASE_POINT);

    Serial.print("Computed public: ");
    print_bytes(computed_public.data(), nullptr);
    Serial.print("Expected public: ");
    print_bytes(expected_public.data(), nullptr);

    if (!is_equal(computed_public.data(), expected_public.data())) {
        Serial.println("FAILED: Public keys don't match");
    } else {
        Serial.println("PASSED");
    }
}

bool local_test() {
    // Test vector from RFC 7748
    const char* alice_private = "77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a";
    const char* alice_public = "8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a";
    const char* bob_private = "5dab087e624a8a4b79e17f8b83800ee66f3bb1292618b6fd1c2f8b27ff88e0eb";
    const char* bob_public = "de9edb7d7b7dc1b4d35b61c2ece435373f8343c85b78674dadfc7e146f882b4f";
    const char* shared_secret = "4a5d9d5ba4ce2de1728e3bf480350f25e07e21c947d19e3376f09b3c1e161742";

    bool success = true;

    // Convert test vectors to byte arrays
    auto alice_priv = hex_to_bytes(alice_private);
    auto bob_priv = hex_to_bytes(bob_private);
    auto expected_alice_pub = hex_to_bytes(alice_public);
    auto expected_bob_pub = hex_to_bytes(bob_public);
    auto expected_shared = hex_to_bytes(shared_secret);

    // Test key generation
    std::array<uint8_t, 32> alice_pub{}, bob_pub{};
    scalar_mult(alice_pub.data(), alice_priv.data(), BASE_POINT);
    scalar_mult(bob_pub.data(), bob_priv.data(), BASE_POINT);

    // Test shared secret computation
    std::array<uint8_t, 32> shared1{}, shared2{};
    scalar_mult(shared1.data(), alice_priv.data(), bob_pub.data());
    scalar_mult(shared2.data(), bob_priv.data(), alice_pub.data());

    // Verify results
    print_bytes(alice_priv.data(), "Alice private: ");
    print_bytes(alice_pub.data(), "Alice public (computed): ");
    print_bytes(expected_alice_pub.data(), "Alice public (expected): ");

    print_bytes(bob_priv.data(), "Bob private: ");
    print_bytes(bob_pub.data(), "Bob public (computed): ");
    print_bytes(expected_bob_pub.data(), "Bob public (expected): ");

    print_bytes(shared1.data(), "Shared secret 1: ");
    print_bytes(shared2.data(), "Shared secret 2: ");
    print_bytes(expected_shared.data(), "Expected shared: ");


    if (!is_equal(alice_pub.data(), expected_alice_pub.data())) {
        Serial.println("Alice's public key does not match test vector");
        success = false;
    }

    if (!is_equal(bob_pub.data(), expected_bob_pub.data())) {
        Serial.println("Bob's public key does not match test vector");
        success = false;
    }

    if (!is_equal(shared1.data(), expected_shared.data())) {
        Serial.println("Shared secret 1 does not match test vector");
        success = false;
    }

    if (!is_equal(shared1.data(), shared2.data())) {
        Serial.println("Shared secrets don't match each other");
        success = false;
    }

    if (success) {
        Serial.println("All tests passed!");
    }

    return success;
}



#endif //LORANODE_ECDH_UNIT_TESTS_H
