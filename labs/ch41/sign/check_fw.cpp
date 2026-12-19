// check_fw.cpp: Lab 41.6's referee. ArduPilot's own Monocypher (3.1.2, from
// libraries/AP_CheckFirmware) checks a firmware image the way the secure bootloader
// does (AP_CheckFirmware.cpp, check_firmware_signature): signature_length must be 72,
// the first 8 bytes must be the signature version 30437, then crypto_check over
// flash1 (before the descriptor) and flash2 (from version_major to the end).
//   check_fw check <public32> <image> <offset>   -> "OK" or "BAD <reason>"
//   check_fw sign  <secret32> <public32> <image> <offset>  -> 64-byte signature, hex
// <offset> is the byte just after the 8-byte descriptor magic.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
#include "monocypher.h"

static std::vector<uint8_t> load(const char *path)
{
    std::ifstream f(path, std::ios::binary);
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
}

static const size_t DESC_LEN = 92;  // crc1, crc2, size, git hash, sig len, 72 B sig

int main(int argc, char **argv)
{
    if (argc < 5) {
        return 2;
    }
    std::string cmd = argv[1];
    size_t off = std::stoul(argv[argc - 1]);
    std::vector<uint8_t> img = load(argv[argc - 2]);
    const uint8_t *flash1 = img.data();
    const uint8_t *flash2 = img.data() + off + DESC_LEN;
    size_t len1 = off, len2 = img.size() - off - DESC_LEN;
    if (cmd == "sign") {
        std::vector<uint8_t> sk = load(argv[2]), pk = load(argv[3]);
        crypto_sign_ctx ctx {};
        auto *a = (crypto_sign_ctx_abstract *)&ctx;
        crypto_sign_init_first_pass(a, sk.data(), pk.data());
        crypto_sign_update(a, flash1, len1);
        crypto_sign_update(a, flash2, len2);
        crypto_sign_init_second_pass(a);
        crypto_sign_update(a, flash1, len1);
        crypto_sign_update(a, flash2, len2);
        uint8_t sig[64];
        crypto_sign_final(a, sig);
        for (uint8_t b : sig) {
            printf("%02x", b);
        }
        printf("\n");
        return 0;
    }
    std::vector<uint8_t> pk = load(argv[2]);
    uint32_t sig_len;
    memcpy(&sig_len, img.data() + off + 16, 4);
    const uint8_t *sig = img.data() + off + 20;
    const uint64_t version = 30437;
    if (sig_len != 72) {
        printf("BAD signature length %u\n", sig_len);
        return 1;
    }
    if (memcmp(&version, sig, 8) != 0) {
        printf("BAD signature version\n");
        return 1;
    }
    crypto_check_ctx ctx {};
    auto *a = (crypto_check_ctx_abstract *)&ctx;
    crypto_check_init(a, sig + 8, pk.data());
    crypto_check_update(a, flash1, len1);
    crypto_check_update(a, flash2, len2);
    if (crypto_check_final(a) == 0) {
        printf("OK\n");
        return 0;
    }
    printf("BAD verification\n");
    return 1;
}
