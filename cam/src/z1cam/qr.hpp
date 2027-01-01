// Minimal QR code encoder (byte mode, error correction level M, versions 1-10: up to 213 bytes),
// written from the QR code standard (ISO/IEC 18004). Used to hand a download link to the phone.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace z1 {

struct QrCode {
    int version = 0;
    int size = 0;   // modules per side (21 + 4 * (version - 1))
    int mask = 0;
    std::vector<std::vector<bool>> dark;  // [row][column], true = dark module
};

// Throws std::runtime_error if the text does not fit in version 10-M.
QrCode qr_encode(const std::string& text);

// building blocks (exposed for tests)
std::vector<uint8_t> qr_rs_remainder(const std::vector<uint8_t>& data, int degree);  // Reed-Solomon ECC bytes
int qr_format_bits(int ecl_bits, int mask);  // 15-bit format word (ecl_bits: L=1, M=0, Q=3, H=2)
int qr_version_bits(int version);            // 18-bit version word (versions >= 7)

}  // namespace z1
