#include <cstdint>
#include <iostream>
#include <array>
#include <cstring>
#include <random>

// Curve25519 prime: p = 2^255 - 19 (little-endian)
constexpr uint8_t P[32] = {
    0xED, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F};

// Base point (x = 9)
constexpr uint8_t BASE_POINT[32] = {9};

void clamp_private_key(uint8_t private_key[32]);
void copy32(uint8_t dest[32], const uint8_t src[32]);
bool is_equal(const uint8_t a[32], const uint8_t b[32]);
void mod_inv(uint8_t res[32], const uint8_t a[32]);
void add_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]);
void sub_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]);
void mul_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]);
void scalar_mult(uint8_t result[32], const uint8_t scalar[32], const uint8_t point[32]);

// Clamps private key according to Curve25519 spec
void clamp_private_key(uint8_t private_key[32]) {
    private_key[0] &= 248;  // Clear last 3 bits
    private_key[31] &= 127; // Clear highest bit
    private_key[31] |= 64;  // Set second-highest bit
}

void copy32(uint8_t dest[32], const uint8_t src[32]) {
    std::memcpy(dest, src, 32);
}

bool is_equal(const uint8_t a[32], const uint8_t b[32]) {
    return std::memcmp(a, b, 32) == 0;
}

// Corrected modular inverse using Fermat's with p-2 (little-endian)
constexpr uint8_t P_MINUS_2[32] = {
    0xEB, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F};

void mod_inv(uint8_t res[32], const uint8_t a[32]) {
    uint8_t base[32], result[32] = {1};
    copy32(base, a);

    for (int i = 0; i < 32; ++i) {
        uint8_t exp_byte = P_MINUS_2[i];
        for (int j = 0; j < 8; ++j) {
            if (exp_byte & 1) {
                mul_mod_p(result, result, base);
            }
            mul_mod_p(base, base, base);
            exp_byte >>= 1;
        }
    }
    copy32(res, result);
}

// Adds two numbers modulo p with proper reduction
void add_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]) {
    uint32_t carry = 0;
    int64_t sum;
    for (int i = 0; i < 32; ++i) {
        sum = a[i] + b[i] + carry;
        res[i] = sum & 0xFF;
        carry = sum >> 8;
    }
    // Reduce by subtracting p if necessary
    uint8_t borrow = 0;
    for (int i = 0; i < 32; ++i) {
        int16_t diff = res[i] - P[i] - borrow;
        borrow = (diff < 0) ? 1 : 0;
    }
    if (!borrow) {
        sub_mod_p(res, res, P);
    }
}

// Subtracts two numbers modulo p
void sub_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]) {
    int32_t borrow = 0;
    for (int i = 0; i < 32; ++i) {
        int32_t diff = a[i] - b[i] - borrow;
        borrow = (diff < 0) ? 1 : 0;
        res[i] = diff & 0xFF;
    }
    // Add p if result is negative
    if (borrow) {
        add_mod_p(res, res, P);
    }
}

// Correct multiplication with Curve25519 reduction
void mul_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]) {
    uint64_t temp[64] = {0};
    // Multiply a and b into temp
    for (int i = 0; i < 32; ++i) {
        uint64_t carry = 0;
        for (int j = 0; j < 32; ++j) {
            temp[i + j] += carry + (uint64_t)a[i] * b[j];
            carry = temp[i + j] >> 8;
            temp[i + j] &= 0xFF;
        }
        temp[i + 32] = carry;
    }
    // Reduce mod p (2^255 - 19)
    for (int i = 51; i >= 32; --i) {
        uint64_t val = temp[i];
        temp[i - 32] += val * 19;
        temp[i - 1] += val >> 8;
    }
    // Propagate carries
    uint64_t carry = 0;
    for (int i = 0; i < 32; ++i) {
        temp[i] += carry;
        carry = temp[i] >> 8;
        temp[i] &= 0xFF;
    }
    // Final subtraction if needed
    uint8_t reduced[32];
    for (int i = 0; i < 32; ++i) reduced[i] = temp[i];
    if (carry || is_equal(reduced, P)) {
        sub_mod_p(reduced, reduced, P);
    }
    copy32(res, reduced);
}

// Corrected Montgomery ladder scalar multiplication
void scalar_mult(uint8_t result[32], const uint8_t scalar[32], const uint8_t point[32]) {
    uint8_t x1[32], x2[32] = {1}, z2[32] = {0}, x3[32], z3[32] = {1};
    copy32(x1, point);
    copy32(x3, point);

    for (int i = 254; i >= 0; --i) {
        bool bit = (scalar[i >> 3] >> (i & 7)) & 1;
        bool swap = bit;
        if (swap) {
            std::swap(x2, x3);
            std::swap(z2, z3);
        }

        uint8_t A[32], B[32], AA[32], BB[32], E[32], C[32], D[32], dA[32], cB[32];

        add_mod_p(A, x2, z2);
        sub_mod_p(B, x2, z2);
        add_mod_p(C, x3, z3);
        sub_mod_p(D, x3, z3);
        mul_mod_p(dA, D, A);
        mul_mod_p(cB, C, B);

        add_mod_p(E, dA, cB);
        sub_mod_p(C, dA, cB);
        mul_mod_p(AA, E, E);
        mul_mod_p(BB, C, C);
        mul_mod_p(x3, AA, BB);

        sub_mod_p(C, AA, BB);
        mul_mod_p(z3, x1, C);
        add_mod_p(AA, AA, BB);
        mul_mod_p(z2, AA, C);

        mul_mod_p(x2, AA, BB);

        if (swap) {
            std::swap(x2, x3);
            std::swap(z2, z3);
        }
    }

    mod_inv(z2, z2);
    mul_mod_p(result, x2, z2);
}

// Generate keys using std::random_device
std::pair<std::array<uint8_t, 32>, std::array<uint8_t, 32>> generate_keys() {
    std::array<uint8_t, 32> private_key, public_key;
    std::random_device rd;
    std::generate(private_key.begin(), private_key.end(), [&](){ return rd() & 0xFF; });

    clamp_private_key(private_key.data());
    scalar_mult(public_key.data(), private_key.data(), BASE_POINT);
    return {private_key, public_key};
}

std::array<uint8_t, 32> compute_shared_secret(const std::array<uint8_t, 32>& private_key, const std::array<uint8_t, 32>& other_public_key) {
    std::array<uint8_t, 32> shared_secret;
    scalar_mult(shared_secret.data(), private_key.data(), other_public_key.data());
    return shared_secret;
}