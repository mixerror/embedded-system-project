#pragma once
// ============================================================================
//  ThingsBoard OTA firmware update over MQTT (chunk protocol "v2/fw").
//  Works on the same TLS MQTT connection the gateway already uses, so no extra
//  certificate or HTTP client is needed.
//
//  Flow:
//   1. after MQTT connects: report current_fw_title / current_fw_version and ask for the
//      shared attributes fw_title, fw_version, fw_checksum, fw_checksum_algorithm, fw_size
//   2. a package is assigned in ThingsBoard -> the same attributes arrive again
//   3. if title/version differ from the running firmware: download chunk by chunk
//      (v2/fw/request/1/chunk/N  ->  v2/fw/response/1/chunk/N), write to the next OTA slot
//   4. check MD5, report fw_state DOWNLOADING -> DOWNLOADED -> VERIFIED -> UPDATING, reboot
//   5. the new firmware reports its version and fw_state UPDATED
//
//  Requirements: a partition scheme with two OTA slots, MQTT buffer >= OTA_CHUNK + 512,
//  package checksum algorithm = MD5.
//
//  Changes in this revision:
//   - attributes are evaluated only after they have been quiet for 1.5 s, so a download never
//     starts with a half-updated set (old fw_size / checksum with a new fw_version)
//   - old size / checksum / algorithm are cleared as soon as a new fw_version arrives
//   - a chunk with the wrong length is re-requested (up to 3 times) before the update fails
//   - the failure message (fw_error in ThingsBoard) and the Serial log show chunk index,
//     received length, expected length and total size
// ============================================================================
#include <Arduino.h>
#include <PubSubClient.h>
#include <Update.h>
#include <MD5Builder.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_task_wdt.h>
#include <esp_flash.h>
#include <strings.h>

#ifndef OTA_CHUNK
#define OTA_CHUNK 4096
#endif

class TbOta {
 public:
  void begin(PubSubClient *c, const char *title, const char *version) {
    mq_ = c;
    title_ = title;
    ver_ = version;
  }

  // call right after a successful mqtt.connect()
  void onConnected() {
    mq_->subscribe("v1/devices/me/attributes");
    mq_->subscribe("v1/devices/me/attributes/response/+");
    mq_->subscribe("v2/fw/response/+/chunk/+");
    if (busy_) {                       // connection dropped in the middle of a download: continue
      requestChunk();
      return;
    }
    report(nullptr);
    mq_->publish("v1/devices/me/attributes/request/1",
                 "{\"sharedKeys\":\"fw_title,fw_version,fw_checksum,fw_checksum_algorithm,fw_size\"}");
  }

  // call from the MQTT callback for every topic that is not an RPC request
  void onMessage(const char *topic, const uint8_t *p, unsigned int len) {
    if (strncmp(topic, "v2/fw/response/", 15) == 0) onChunk(topic, p, len);
    else if (strncmp(topic, "v1/devices/me/attributes", 24) == 0) onAttrs(p, len);
  }

  // call often from loop() (only while MQTT is connected)
  void service() {
    if (!busy_) {
      if (evalPending_ && millis() - attrMs_ > 1500) {   // attributes have been quiet: decide now
        evalPending_ = false;
        evaluate();
      }
      return;
    }
    if (millis() - lastReqMs_ > 15000) {
      if (++retries_ > 3) { fail("chunk timeout"); return; }
      Serial.printf("OTA: chunk %u timeout, retry %u\n", (unsigned)chunkIdx_, (unsigned)retries_);
      requestChunk();
    }
  }

  bool busy() const { return busy_; }

 private:
  PubSubClient *mq_ = nullptr;
  const char *title_ = "";
  const char *ver_ = "";
  char fwTitle_[48] = "", fwVer_[32] = "", fwSum_[40] = "", fwAlg_[16] = "", failedVer_[32] = "";
  uint32_t fwSize_ = 0, received_ = 0, chunkIdx_ = 0, lastReqMs_ = 0, attrMs_ = 0;
  uint8_t retries_ = 0;
  uint8_t hdr_[16] = {0};          // first 16 bytes of the image (header)
  MD5Builder md5_;                 // MD5 of what was really received
  uint32_t crcs_[1024];            // CRC32 of every received chunk (up to 4 MB)
  uint32_t badChunks_ = 0, firstBad_ = 0, lastBad_ = 0, lastLen_ = 0;
  esp_ota_handle_t otaH_ = 0;
  const esp_partition_t *otaPart_ = nullptr;
  uint8_t blk_[OTA_CHUNK];         // scratch buffer for flash read-back
  uint8_t first4k_[OTA_CHUNK];     // copy of chunk 0 (image header) for comparison
  uint8_t last_[OTA_CHUNK];        // copy of the final chunk (used to repair it if the flash write was bad)

  static uint32_t crc32(const uint8_t *d, size_t n) {
    static const uint32_t T[16] = {0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4,
                                   0x4DB26158, 0x5005713C, 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
                                   0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C};
    uint32_t c = 0xFFFFFFFF;
    while (n--) {
      c ^= *d++;
      c = T[c & 15] ^ (c >> 4);
      c = T[c & 15] ^ (c >> 4);
    }
    return ~c;
  }
  bool busy_ = false, sentUpdated_ = false, evalPending_ = false;

  static bool jget(const char *json, const char *key, char *out, size_t cap) {
    char pat[40];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char *k = strstr(json, pat);
    if (!k) return false;
    k += strlen(pat);
    while (*k == ' ' || *k == ':') k++;
    const bool q = (*k == '"');
    if (q) k++;
    size_t i = 0;
    while (*k && i + 1 < cap && (q ? *k != '"' : (*k != ',' && *k != '}' && *k != ' '))) out[i++] = *k++;
    out[i] = 0;
    return i > 0;
  }

  void report(const char *state, const char *err = nullptr) {
    char b[700];
    int n = snprintf(b, sizeof b, "{\"current_fw_title\":\"%s\",\"current_fw_version\":\"%s\"", title_, ver_);
    if (state) n += snprintf(b + n, sizeof b - n, ",\"fw_state\":\"%s\"", state);
    if (err) n += snprintf(b + n, sizeof b - n, ",\"fw_error\":\"%s\"", err);
    snprintf(b + n, sizeof b - n, "}");
    mq_->publish("v1/devices/me/telemetry", b);
  }

  void fail(const char *msg) {
    Serial.printf("OTA FAILED: %s\n", msg);
    if (otaH_) { esp_ota_abort(otaH_); otaH_ = 0; }
    busy_ = false;
    strlcpy(failedVer_, fwVer_, sizeof failedVer_);   // do not retry this version in a loop
    report("FAILED", msg);
  }

  void onAttrs(const uint8_t *p, unsigned int len) {
    static char buf[512];
    if (len == 0 || len >= sizeof buf) return;
    memcpy(buf, p, len);
    buf[len] = 0;
    char t[48];
    bool got = false;
    if (jget(buf, "fw_version", t, sizeof t)) {
      if (strcmp(t, fwVer_) != 0) {                   // new package: forget the old package's details
        fwSum_[0] = 0;
        fwAlg_[0] = 0;
        fwSize_ = 0;
      }
      strlcpy(fwVer_, t, sizeof fwVer_);
      got = true;
    }
    if (jget(buf, "fw_title", t, sizeof t)) { strlcpy(fwTitle_, t, sizeof fwTitle_); got = true; }
    if (jget(buf, "fw_checksum", t, sizeof t)) {
      strlcpy(fwSum_, t, sizeof fwSum_);
      for (char *c = fwSum_; *c; c++) *c = (char)tolower(*c);
      got = true;
    }
    if (jget(buf, "fw_checksum_algorithm", t, sizeof t)) { strlcpy(fwAlg_, t, sizeof fwAlg_); got = true; }
    if (jget(buf, "fw_size", t, sizeof t)) { fwSize_ = strtoul(t, nullptr, 10); got = true; }
    if (got && !busy_) {                               // evaluate later, when the burst of attributes is over
      attrMs_ = millis();
      evalPending_ = true;
    }
  }

  void evaluate() {
    if (busy_ || !fwTitle_[0] || !fwVer_[0]) return;
    if (!strcmp(fwTitle_, title_) && !strcmp(fwVer_, ver_)) {   // already running this package
      if (!sentUpdated_) { report("UPDATED"); sentUpdated_ = true; }
      return;
    }
    if (!strcmp(fwVer_, failedVer_)) return;
    if (fwSize_ == 0 || !fwSum_[0] || !fwAlg_[0]) return;       // attributes not complete yet
    start();
  }

  // Erase the part of the OTA partition that the new image will use and READ IT BACK to make sure
  // every byte is 0xFF. (Flash can only turn 1 into 0; if an erase silently does nothing, the new
  // data is ANDed with the old firmware and the image is corrupt.)
  // Why does erase not work? Print the flash chip id, its protection state, try the low-level erase
  // directly, and test erase on an unused sector at the end of the same partition.
  void flashDiag(const esp_partition_t *part, char *sum, size_t cap) {
    uint32_t id = 0;
    esp_flash_read_id(nullptr, &id);
    bool prot = false;
    esp_flash_region_t reg = {part->address, part->size};
    const esp_err_t pe = esp_flash_get_protected_region(nullptr, &reg, &prot);
    Serial.printf("OTA diag: flash id=0x%06X size=%uMB mode=%u, protection query: %s protected=%d\n", (unsigned)id,
                  (unsigned)(ESP.getFlashChipSize() >> 20), (unsigned)ESP.getFlashChipMode(), esp_err_to_name(pe),
                  (int)prot);
    if (pe == ESP_OK && prot) {
      const esp_err_t ue = esp_flash_set_protected_region(nullptr, &reg, false);
      Serial.printf("OTA diag: unprotect partition: %s\n", esp_err_to_name(ue));
    }
    uint8_t b[8] = {0};
    const esp_err_t ee = esp_flash_erase_region(nullptr, part->address, 4096);
    esp_partition_read(part, 0, b, sizeof b);
    Serial.printf("OTA diag: direct erase of sector 0: %s, bytes now %02X %02X %02X %02X\n", esp_err_to_name(ee),
                  b[0], b[1], b[2], b[3]);
    const bool direct = (b[0] == 0xFF && b[1] == 0xFF && b[2] == 0xFF && b[3] == 0xFF);

    // test on the last sector of the partition (unused by the image): write zeros, erase, read
    const uint32_t toff = part->size - 4096;
    uint8_t z[16] = {0}, r[16];
    esp_partition_erase_range(part, toff, 4096);
    esp_partition_write(part, toff, z, sizeof z);
    esp_partition_read(part, toff, r, sizeof r);
    const bool wrote = (r[0] == 0 && r[15] == 0);
    esp_partition_erase_range(part, toff, 4096);
    esp_partition_read(part, toff, r, sizeof r);
    const bool tail = (r[0] == 0xFF && r[15] == 0xFF);
    Serial.printf("OTA diag: tail sector 0x%x: write %s, erase %s\n", (unsigned)toff, wrote ? "OK" : "FAILED",
                  tail ? "OK" : "FAILED (still 00)");
    snprintf(sum, cap, "id=%06X prot=%d(%s) directErase=%s tail:write=%s erase=%s", (unsigned)id, (int)prot,
             esp_err_to_name(pe), direct ? "OK" : "NO", wrote ? "OK" : "NO", tail ? "OK" : "NO");
  }

    bool eraseVerified(const esp_partition_t *part, uint32_t size, char *err, size_t cap) {
    static uint8_t sec[4096];
    const uint32_t BLK = 65536;                       // this flash only erases 64KB blocks reliably here
    uint32_t span = (size + BLK - 1) & ~(BLK - 1);
    if (span > part->size) span = part->size;
    Serial.printf("OTA: preparing %s (%u KB): 64KB block erase + verify\n", part->label, (unsigned)(span >> 10));
    for (uint32_t off = 0; off < span; off += BLK) {
      const uint32_t len = (span - off) < BLK ? (span - off) : BLK;
      if (esp_partition_erase_range(part, off, len) != ESP_OK) {
        snprintf(err, cap, "erase call failed at 0x%x", (unsigned)off);
        return false;
      }
      for (uint32_t o = 0; o < len; o += 4096) {
        if (esp_partition_read(part, off + o, sec, sizeof sec) != ESP_OK) {
          snprintf(err, cap, "flash read failed at 0x%x", (unsigned)(off + o));
          return false;
        }
        uint32_t bad = 0;
        for (uint32_t k = 0; k < sizeof sec; k++) if (sec[k] != 0xFF) bad++;
        if (bad) {
          char dsum[96];
          flashDiag(part, dsum, sizeof dsum);
          snprintf(err, cap, "erase ineffective at 0x%x (%u bytes not FF) | %s", (unsigned)(off + o), (unsigned)bad, dsum);
          return false;
        }
      }
      mq_->loop();
      esp_task_wdt_reset();
    }
    Serial.println("OTA: partition ready (all FF)");
    return true;
  }

  void start() {
    Serial.printf("OTA: %s %s -> %s %s (%u bytes, chunk %u)\n", title_, ver_, fwTitle_, fwVer_,
                  (unsigned)fwSize_, (unsigned)OTA_CHUNK);
    if (strcasecmp(fwAlg_, "MD5") != 0) { fail("package checksum algorithm must be MD5"); return; }
    otaPart_ = esp_ota_get_next_update_partition(nullptr);
    if (!otaPart_ || fwSize_ > otaPart_->size) { fail("no OTA partition or package too big"); return; }
    {
      char eerr[200];
      if (!eraseVerified(otaPart_, fwSize_, eerr, sizeof eerr)) { fail(eerr); return; }
    }
    {
      const esp_err_t e = esp_ota_begin(otaPart_, OTA_WITH_SEQUENTIAL_WRITES, &otaH_);   // erases sector by sector
      if (e != ESP_OK) {
        char m[80];
        snprintf(m, sizeof m, "esp_ota_begin failed: %s", esp_err_to_name(e));
        otaH_ = 0;
        fail(m);
        return;
      }
    }
    busy_ = true;
    received_ = 0;
    chunkIdx_ = 0;
    retries_ = 0;
    memset(hdr_, 0, sizeof hdr_);
    md5_.begin();
    report("DOWNLOADING");
    requestChunk();
  }

  void requestChunk() {
    char topic[56], pl[12];
    snprintf(topic, sizeof topic, "v2/fw/request/1/chunk/%u", (unsigned)chunkIdx_);
    snprintf(pl, sizeof pl, "%u", (unsigned)OTA_CHUNK);
    mq_->publish(topic, pl);
    lastReqMs_ = millis();
  }

  void onChunk(const char *topic, const uint8_t *p, unsigned int len) {
    if (!busy_) return;
    const char *c = strstr(topic, "/chunk/");
    if (!c) return;
    if (strtoul(c + 7, nullptr, 10) != chunkIdx_) return;       // stale or duplicate chunk
    if (len == 0) {
      fail("empty chunk: package has no file data or is no longer assigned");
      return;
    }
    const uint32_t left = fwSize_ - received_;
    const uint32_t want = left < OTA_CHUNK ? left : OTA_CHUNK;
    if (len != want) {
      Serial.printf("OTA: chunk %u len=%u want=%u received=%u fwSize=%u (try %u)\n", (unsigned)chunkIdx_,
                    len, (unsigned)want, (unsigned)received_, (unsigned)fwSize_, (unsigned)(retries_ + 1));
      if (++retries_ > 3) {
        char m[96];
        snprintf(m, sizeof m, "unexpected chunk size idx=%u len=%u want=%u size=%u", (unsigned)chunkIdx_, len,
                 (unsigned)want, (unsigned)fwSize_);
        fail(m);
      } else {
        requestChunk();
      }
      return;
    }
    if (received_ + len >= fwSize_) { memcpy(last_, p, len); lastLen_ = len; }   // final chunk: keep a copy
    {
      const esp_err_t we = esp_ota_write(otaH_, p, len);
      if (we != ESP_OK) {
        char m[80];
        snprintf(m, sizeof m, "flash write failed at chunk %u: %s", (unsigned)chunkIdx_, esp_err_to_name(we));
        fail(m);
        return;
      }
    }
    if (chunkIdx_ == 0) { memcpy(first4k_, p, len); if (len >= sizeof hdr_) memcpy(hdr_, p, sizeof hdr_); }
    md5_.add(const_cast<uint8_t *>(p), len);
    if (chunkIdx_ < 1024) crcs_[chunkIdx_] = crc32(p, len);
    received_ += len;
    chunkIdx_++;
    retries_ = 0;
    if ((chunkIdx_ & 15) == 0) Serial.printf("OTA: %u / %u bytes\n", (unsigned)received_, (unsigned)fwSize_);
    if (received_ < fwSize_) { requestChunk(); return; }
    finish();
  }

  // print how the flash content differs from what was sent (first 8 differing bytes)
  void dumpDiff(uint32_t idx, const uint8_t *sent, const uint8_t *fl, uint32_t n) {
    uint32_t cnt = 0;
    for (uint32_t i = 0; i < n; i++) {
      if (sent[i] == fl[i]) continue;
      if (cnt < 8) Serial.printf("OTA:   chunk %u byte %u: sent=%02X flash=%02X xor=%02X\n", (unsigned)idx,
                                 (unsigned)i, sent[i], fl[i], (unsigned)(sent[i] ^ fl[i]));
      cnt++;
    }
    Serial.printf("OTA: chunk %u: %u of %u bytes differ\n", (unsigned)idx, (unsigned)cnt, (unsigned)n);
  }

  // read the OTA partition back from flash and compare every chunk with what was received
  // returns: 1 = flash content matches, 0 = differs, -1 = could not read
  int readBack(char *info, size_t cap) {
    const esp_partition_t *part = esp_ota_get_next_update_partition(nullptr);
    const esp_partition_t *run = esp_ota_get_running_partition();
    badChunks_ = firstBad_ = lastBad_ = 0;
    if (!part) { snprintf(info, cap, "no next OTA partition"); return -1; }
    snprintf(info, cap, "part=%s@0x%x run=%s@0x%x chip=%uMB mode=%u %uMHz", part->label, (unsigned)part->address,
             run ? run->label : "?", run ? (unsigned)run->address : 0, (unsigned)(ESP.getFlashChipSize() >> 20),
             (unsigned)ESP.getFlashChipMode(), (unsigned)(ESP.getFlashChipSpeed() / 1000000));
    Serial.printf("OTA: writing to %s (partition size %u)\n", info, (unsigned)part->size);
    const uint32_t total = (received_ + OTA_CHUNK - 1) / OTA_CHUNK;
    bool first = true;
    for (uint32_t i = 0; i < total && i < 1024; i++) {
      const uint32_t off = i * OTA_CHUNK;
      const uint32_t n = (received_ - off) < OTA_CHUNK ? (received_ - off) : OTA_CHUNK;
      if (esp_partition_read(part, off, blk_, n) != ESP_OK) {
        Serial.printf("OTA: flash read failed at offset %u\n", (unsigned)off);
        return -1;
      }
      if (crc32(blk_, n) != crcs_[i]) {
        if (first) {
          first = false;
          firstBad_ = i;
          Serial.printf("OTA: first bad chunk %u (offset 0x%x), flash bytes:", (unsigned)i, (unsigned)off);
          for (int k = 0; k < 16; k++) Serial.printf(" %02X", blk_[k]);
          Serial.println();
        }
        const uint8_t *sent = (i == 0) ? first4k_ : (i == total - 1 ? last_ : nullptr);
        if (sent) dumpDiff(i, sent, blk_, n);
        static uint8_t again[OTA_CHUNK];
        if (esp_partition_read(part, off, again, n) == ESP_OK)
          Serial.printf("OTA: chunk %u re-read: %s\n", (unsigned)i,
                        memcmp(again, blk_, n) == 0 ? "identical (stable)" : "DIFFERENT (reads are unstable)");
        lastBad_ = i;
        badChunks_++;
      }
      mq_->loop();                 // keep the MQTT connection alive while reading
    }
    Serial.printf("OTA: flash check: %u of %u chunks differ (first %u, last %u)\n", (unsigned)badChunks_,
                  (unsigned)total, (unsigned)firstBad_, (unsigned)lastBad_);
    Serial.print("OTA: sent first 16 bytes:");
    for (int i = 0; i < 16; i++) Serial.printf(" %02X", hdr_[i]);
    Serial.println();
    return badChunks_ == 0 ? 1 : 0;
  }

  // The flash write of the final (short) chunk was bad: compare byte by byte, rewrite that sector
  // ourselves, check it again and only then ask the bootloader to boot the new image.
  bool repairTail() {
    const esp_partition_t *part = esp_ota_get_next_update_partition(nullptr);
    if (!part || badChunks_ != 1 || !lastLen_) return false;
    const uint32_t total = (received_ + OTA_CHUNK - 1) / OTA_CHUNK;
    if (firstBad_ != total - 1) return false;                   // damage is not only in the last chunk
    const uint32_t off = firstBad_ * OTA_CHUNK;
    if (esp_partition_read(part, off, blk_, lastLen_) != ESP_OK) return false;
    uint32_t firstDiff = 0xFFFFFFFF, diffs = 0;
    for (uint32_t i = 0; i < lastLen_; i++)
      if (blk_[i] != last_[i]) { if (firstDiff == 0xFFFFFFFF) firstDiff = i; diffs++; }
    Serial.printf("OTA: last chunk len=%u: %u bytes differ, first at byte %u\n", (unsigned)lastLen_,
                  (unsigned)diffs, (unsigned)firstDiff);
    Serial.println("OTA: rewriting the last sector and trying to activate again");
    memset(blk_, 0xFF, sizeof blk_);
    memcpy(blk_, last_, lastLen_);
    const uint32_t wlen = (lastLen_ + 3) & ~3u;                 // flash writes are 4-byte aligned
    if (esp_partition_erase_range(part, off, OTA_CHUNK) != ESP_OK) return false;
    if (esp_partition_write(part, off, blk_, wlen) != ESP_OK) return false;
    static uint8_t chk[OTA_CHUNK];
    if (esp_partition_read(part, off, chk, lastLen_) != ESP_OK) return false;
    if (memcmp(chk, last_, lastLen_) != 0) { Serial.println("OTA: rewrite still differs"); return false; }
    const esp_err_t e = esp_ota_set_boot_partition(part);       // verifies the whole image again
    Serial.printf("OTA: set boot partition: %s\n", esp_err_to_name(e));
    return e == ESP_OK;
  }

  void finish() {
    report("DOWNLOADED");
    md5_.calculate();
    const String rxMd5 = md5_.toString();
    const uint16_t chip = hdr_[12] | (hdr_[13] << 8);       // 0x0009 = ESP32-S3
    Serial.printf("OTA: received %u/%u bytes, md5 rx=%s exp=%s %s\n", (unsigned)received_, (unsigned)fwSize_,
                  rxMd5.c_str(), fwSum_, rxMd5.equalsIgnoreCase(fwSum_) ? "(match)" : "(MISMATCH)");
    Serial.printf("OTA: image header magic=0x%02X segments=%u chip=0x%04X\n", hdr_[0], hdr_[1], chip);
    esp_err_t endErr = esp_ota_end(otaH_);                      // validates the whole image (checksum + SHA-256)
    otaH_ = 0;
    const bool md5ok = rxMd5.equalsIgnoreCase(fwSum_);
    if (endErr == ESP_OK && md5ok) endErr = esp_ota_set_boot_partition(otaPart_);
    if (endErr != ESP_OK || !md5ok) {
      char pinfo[128];
      const int rb = readBack(pinfo, sizeof pinfo);
      if (rb == 0 && repairTail()) {                            // repaired: boot the new image
        busy_ = false;
        report("VERIFIED");
        report("UPDATING");
        Serial.println("OTA: repaired, rebooting");
        for (int i = 0; i < 10; i++) { mq_->loop(); delay(50); }
        ESP.restart();
        return;
      }
      char m[360];
      snprintf(m, sizeof m, "verify failed err=%u (%s) rx=%u/%u md5 %s | flash %s bad=%u first=%u last=%u | %s",
               (unsigned)endErr, md5ok ? esp_err_to_name(endErr) : "md5 mismatch", (unsigned)received_, (unsigned)fwSize_,
               rxMd5.equalsIgnoreCase(fwSum_) ? "match" : "MISMATCH",
               rb == 1 ? "OK" : (rb == 0 ? "DIFFERENT" : "unreadable"), (unsigned)badChunks_,
               (unsigned)firstBad_, (unsigned)lastBad_, pinfo);
      fail(m);
      return;
    }
    busy_ = false;
    report("VERIFIED");
    report("UPDATING");
    Serial.println("OTA: done, rebooting");
    for (int i = 0; i < 10; i++) { mq_->loop(); delay(50); }
    ESP.restart();
  }
};