/*
 * MeshCore low-power node, driven by a host MCU over UART.
 *
 * The node sleeps in Stop2 (radio asleep, a few uA) until the host wakes it over the
 * LPUART, sends a group-channel message or a direct message (with ACK and retries),
 * listens for a short window after transmitting, then goes back to sleep. It never
 * repeats other nodes' packets. It can also wake on its own (RTC) to send a periodic
 * advert so other nodes learn its name and public key.
 *
 * Host protocol: one ASCII command per line, see README.md in this folder.
 *
 * Currently STM32WL only (Stop2 entry and LPUART wake-up via STM32duino Low Power).
 */
#include <Arduino.h>
#include <Mesh.h>

#if !defined(STM32_PLATFORM)
  #error "lowpower_node currently supports STM32WL targets only"
#endif

#include <InternalFileSystem.h>
#include <helpers/ArduinoHelpers.h>
#include <helpers/StaticPoolPacketManager.h>
#include <helpers/SimpleMeshTables.h>
#include <helpers/IdentityStore.h>
#include <helpers/stm32/STM32RTCClock.h>
#include <STM32LowPower.h>
#include <stm32wlxx_ll_pwr.h>

// From densaugeo/base64. Its header defines the functions (not inline) and BaseChatMesh.cpp
// already includes it, so only declare what we use here.
unsigned int decode_base64(const unsigned char input[], unsigned int input_length, unsigned char output[]);
#include <target.h>

/* ---------------------------------- CONFIGURATION ------------------------------------- */

#define FIRMWARE_VER_TEXT   "lowpower_node v1"

#ifndef LORA_CR
  #define LORA_CR  5
#endif
#ifndef MAX_CONTACTS
  #define MAX_CONTACTS  16
#endif
#ifndef ADVERT_NAME
  #define ADVERT_NAME  "LP Node"
#endif
#ifndef LP_UART_BAUD
  #define LP_UART_BAUD  115200
#endif
#ifndef LP_RX_WINDOW_MS             // listen this long after each transmission
  #define LP_RX_WINDOW_MS  2000
#endif
#ifndef LP_ADVERT_HOURS             // periodic flood advert, 0 = only on boot / on request
  #define LP_ADVERT_HOURS  24
#endif
#ifndef LP_DM_ATTEMPTS              // total tries for a direct message (last one floods)
  #define LP_DM_ATTEMPTS  3
#endif
#ifndef LP_AWAKE_MIN_MS             // stay awake this long after the last UART byte
  #define LP_AWAKE_MIN_MS  50
#endif
#define LP_LINE_TIMEOUT_MS  500     // drop a partial command line after this long

#include <helpers/BaseChatMesh.h>

#define SEND_TIMEOUT_BASE_MILLIS          500
#define FLOOD_SEND_TIMEOUT_FACTOR         16.0f
#define DIRECT_SEND_PERHOP_FACTOR         6.0f
#define DIRECT_SEND_PERHOP_EXTRA_MILLIS   250

#define PREFS_FILE     "/lp_prefs"
#define CONTACTS_FILE  "/contacts"
#define PREFS_MAGIC    0x4C504E31   // "LPN1"

/* -------------------------------------------------------------------------------------- */

struct LowPowerPrefs {   // persisted to PREFS_FILE
  uint32_t magic;
  char node_name[32];
  char channel_name[32];
  char channel_psk[48];  // base64, empty = no channel configured
  float freq, bw;
  uint8_t sf, cr;
  int8_t tx_power_dbm;
  uint8_t reserved;
  uint16_t rx_window_ms;
  uint16_t advert_hours;
};

static File openWrite(FILESYSTEM* fs, const char* filename) {
  fs->remove(filename);
  return fs->open(filename, FILE_O_WRITE);
}

static bool parseUint(const char* sp, uint32_t& out) {
  if (*sp < '0' || *sp > '9') return false;
  uint32_t n = 0;
  while (*sp >= '0' && *sp <= '9') n = n * 10 + (*sp++ - '0');
  out = n;
  return *sp == 0;
}

class LowPowerNode : public BaseChatMesh {
  FILESYSTEM* _fs;
  LowPowerPrefs _prefs;
  bool _has_channel;

  char _line[64 + MAX_TEXT_LEN];
  int _line_len;
  unsigned long _line_started;
  unsigned long _stay_awake_until;
  bool _sleep_now;
  uint16_t _next_id;

  // channel messages waiting to go on air (ids, FIFO)
  uint16_t _chan_ids[4];
  uint8_t _chan_count;

  // the one direct message in progress
  ContactInfo* _dm_to;
  char _dm_text[MAX_TEXT_LEN + 1];
  uint32_t _dm_timestamp;
  uint32_t _dm_expected_ack;
  unsigned long _dm_deadline;
  uint8_t _dm_attempt;
  uint16_t _dm_id;

  uint32_t _next_advert;   // RTC epoch, 0 = none scheduled

  void keepAwakeFor(unsigned long ms) {
    unsigned long until = _ms->getMillis() + ms;
    if ((long)(until - _stay_awake_until) > 0) _stay_awake_until = until;
  }

  void loadPrefs() {
    memset(&_prefs, 0, sizeof(_prefs));
    if (_fs->exists(PREFS_FILE)) {
      File file = _fs->open(PREFS_FILE, FILE_O_READ);
      if (file) {
        file.read((uint8_t *)&_prefs, sizeof(_prefs));
        file.close();
      }
    }
    if (_prefs.magic != PREFS_MAGIC) {   // first boot or format change: defaults
      memset(&_prefs, 0, sizeof(_prefs));
      _prefs.magic = PREFS_MAGIC;
      StrHelper::strncpy(_prefs.node_name, ADVERT_NAME, sizeof(_prefs.node_name));
      _prefs.freq = LORA_FREQ;
      _prefs.bw = LORA_BW;
      _prefs.sf = LORA_SF;
      _prefs.cr = LORA_CR;
      _prefs.tx_power_dbm = LORA_TX_POWER;
      _prefs.rx_window_ms = LP_RX_WINDOW_MS;
      _prefs.advert_hours = LP_ADVERT_HOURS;
    }
  }

  void savePrefsFile() {
    File file = openWrite(_fs, PREFS_FILE);
    if (file) {
      file.write((const uint8_t *)&_prefs, sizeof(_prefs));
      file.close();
    }
  }

  void loadContacts() {
    if (!_fs->exists(CONTACTS_FILE)) return;
    File file = _fs->open(CONTACTS_FILE, FILE_O_READ);
    if (!file) return;
    while (true) {
      ContactInfo c;
      memset(&c, 0, sizeof(c));
      uint8_t pub_key[PUB_KEY_SIZE];
      bool ok = (file.read(pub_key, PUB_KEY_SIZE) == PUB_KEY_SIZE);
      ok = ok && (file.read((uint8_t *)c.name, sizeof(c.name)) == sizeof(c.name));
      ok = ok && (file.read(&c.out_path_len, 1) == 1);
      ok = ok && (file.read(c.out_path, sizeof(c.out_path)) == sizeof(c.out_path));
      if (!ok) break;   // EOF
      c.id = mesh::Identity(pub_key);
      c.type = ADV_TYPE_CHAT;
      if (!addContact(c)) break;   // full
    }
    file.close();
  }

  void saveContacts() {
    File file = openWrite(_fs, CONTACTS_FILE);
    if (!file) return;
    ContactsIterator iter = startContactsIterator();
    ContactInfo c;
    while (iter.hasNext(this, c)) {
      if (c.isEmptySlot()) continue;
      bool ok = (file.write(c.id.pub_key, PUB_KEY_SIZE) == PUB_KEY_SIZE);
      ok = ok && (file.write((uint8_t *)c.name, sizeof(c.name)) == sizeof(c.name));
      ok = ok && (file.write(&c.out_path_len, 1) == 1);
      ok = ok && (file.write(c.out_path, sizeof(c.out_path)) == sizeof(c.out_path));
      if (!ok) break;
    }
    file.close();
  }

  // (Re)configure the single group channel, kept in slot 0, from the stored prefs.
  bool applyChannel() {
    _has_channel = false;
    if (_prefs.channel_psk[0] == 0) return false;
    ChannelDetails ch;
    memset(&ch, 0, sizeof(ch));
    uint8_t key[64];   // decode into a roomy buffer, the key must be 16 or 32 bytes
    int len = decode_base64((unsigned char *)_prefs.channel_psk, strlen(_prefs.channel_psk), key);
    if (len != 16 && len != 32) return false;
    memcpy(ch.channel.secret, key, len);
    StrHelper::strncpy(ch.name, _prefs.channel_name, sizeof(ch.name));
    _has_channel = setChannel(0, ch);   // also derives the channel hash
    return _has_channel;
  }

  // Find a contact by name prefix, or by public-key hex prefix (>= 8 hex chars).
  ContactInfo* findContact(const char* key) {
    int len = strlen(key);
    if (len >= 8 && len <= 2 * PUB_KEY_SIZE && (len % 2) == 0) {
      uint8_t prefix[PUB_KEY_SIZE];
      if (mesh::Utils::fromHex(prefix, len / 2, key)) {
        ContactInfo* c = lookupContactByPubKey(prefix, len / 2);
        if (c) return c;
      }
    }
    return searchContactsByPrefix(key);
  }

  void finishDM(bool acked) {
    if (!_dm_to) return;
    Serial.printf("%s %u\n", acked ? "ACK" : "FAIL", _dm_id);
    _dm_to = NULL;
    _dm_expected_ack = 0;
    // BaseChatMesh's own ACK timer may still fire later; onSendTimeout() ignores it.
  }

  void sendDMAttempt() {
    uint32_t est_timeout;
    int rc = sendMessage(*_dm_to, _dm_timestamp, _dm_attempt, _dm_text, _dm_expected_ack, est_timeout);
    if (rc == MSG_SEND_FAILED) {
      finishDM(false);
    } else {
      // Own ACK deadline: BaseChatMesh::loop() zeroes its timer right after onSendTimeout(),
      // so a retry started from that callback would never time out.
      _dm_deadline = _ms->getMillis() + est_timeout;
    }
  }

  void checkDMTimeout() {
    if (!_dm_to || !millisHasNowPassed(_dm_deadline)) return;
    _dm_attempt++;
    if (_dm_attempt >= LP_DM_ATTEMPTS) {
      finishDM(false);
      return;
    }
    if (_dm_attempt == LP_DM_ATTEMPTS - 1 && _dm_to->out_path_len != OUT_PATH_UNKNOWN) {
      resetPathTo(*_dm_to);   // last try: flood, in case the stored path went stale
    }
    sendDMAttempt();
  }

  void scheduleNextAdvert() {
    _next_advert = _prefs.advert_hours ? getRTCClock()->getCurrentTime() + (uint32_t)_prefs.advert_hours * 3600 : 0;
  }

protected:
  float getAirtimeBudgetFactor() const override { return 1.0f; }
  int calcRxDelay(float score, uint32_t air_time) const override { return 0; }
  bool allowPacketForward(const mesh::Packet* packet) override { return false; }   // never repeat
  // Contacts come from the host only: never add nodes whose adverts we happen to hear.
  // (BaseChatMesh's advert path consults shouldAutoAddContactType(), not isAutoAddEnabled().)
  bool isAutoAddEnabled() const override { return false; }
  bool shouldAutoAddContactType(uint8_t type) const override { return false; }

  void logTx(mesh::Packet* pkt, int len) override {
    if (pkt->getPayloadType() == PAYLOAD_TYPE_GRP_TXT && _chan_count > 0) {
      Serial.printf("SENT %u\n", _chan_ids[0]);
      memmove(_chan_ids, _chan_ids + 1, (--_chan_count) * sizeof(_chan_ids[0]));
    }
    keepAwakeFor(_prefs.rx_window_ms);
  }
  void logTxFail(mesh::Packet* pkt, int len) override {
    if (pkt->getPayloadType() == PAYLOAD_TYPE_GRP_TXT && _chan_count > 0) {
      Serial.printf("FAIL %u\n", _chan_ids[0]);
      memmove(_chan_ids, _chan_ids + 1, (--_chan_count) * sizeof(_chan_ids[0]));
    }
  }

  void onDiscoveredContact(ContactInfo& contact, bool is_new, uint8_t path_len, const uint8_t* path) override { }

  void onContactPathUpdated(const ContactInfo& contact) override {
    saveContacts();   // rare: first reply after a flooded DM
  }

  ContactInfo* processAck(const uint8_t* data) override {
    if (_dm_to && _dm_expected_ack != 0 && memcmp(data, &_dm_expected_ack, 4) == 0) {
      ContactInfo* from = _dm_to;
      finishDM(true);
      return from;
    }
    return NULL;
  }

  void onSendTimeout() override { }   // DM timeouts are tracked by checkDMTimeout()

  void onMessageRecv(const ContactInfo& from, mesh::Packet* pkt, uint32_t sender_timestamp, const char* text) override {
    char prefix[9];
    mesh::Utils::toHex(prefix, from.id.pub_key, 4);
    Serial.printf("MSG %s %s\n", prefix, text);
    keepAwakeFor(_prefs.rx_window_ms);   // give the host a moment to reply
  }

  void onChannelMessageRecv(const mesh::GroupChannel& channel, mesh::Packet* pkt, uint32_t timestamp, const char* text) override {
    Serial.printf("CHMSG %s\n", text);
  }

  void onCommandDataRecv(const ContactInfo& from, mesh::Packet* pkt, uint32_t sender_timestamp, const char* text) override { }
  void onCLICommandRecv(const ContactInfo& contact, mesh::Packet* pkt, uint32_t sender_timestamp, const char* text, char* reply) override { }
  void onSignedMessageRecv(const ContactInfo& from, mesh::Packet* pkt, uint32_t sender_timestamp, const uint8_t* sender_prefix, const char* text) override { }
  void onChannelDataRecv(const mesh::GroupChannel& channel, mesh::Packet* pkt, uint16_t data_type, const uint8_t* data, size_t data_len) override { }
  uint8_t onContactRequest(const ContactInfo& contact, uint32_t sender_timestamp, const uint8_t* data, uint8_t len, uint8_t* reply) override { return 0; }
  void onContactResponse(const ContactInfo& contact, const uint8_t* data, uint8_t len) override { }

  uint32_t calcFloodTimeoutMillisFor(uint32_t pkt_airtime_millis) const override {
    return SEND_TIMEOUT_BASE_MILLIS + (FLOOD_SEND_TIMEOUT_FACTOR * pkt_airtime_millis);
  }
  uint32_t calcDirectTimeoutMillisFor(uint32_t pkt_airtime_millis, uint8_t path_len) const override {
    uint8_t path_hash_count = path_len & 63;
    return SEND_TIMEOUT_BASE_MILLIS +
         ((pkt_airtime_millis * DIRECT_SEND_PERHOP_FACTOR + DIRECT_SEND_PERHOP_EXTRA_MILLIS) * (path_hash_count + 1));
  }

public:
  LowPowerNode(mesh::Radio& radio, mesh::RNG& rng, mesh::RTCClock& rtc, SimpleMeshTables& tables)
     : BaseChatMesh(radio, *new ArduinoMillis(), rng, rtc, *new StaticPoolPacketManager(8), tables) {
    _line_len = 0;
    _line_started = 0;
    _stay_awake_until = 0;
    _sleep_now = false;
    _next_id = 1;
    _chan_count = 0;
    _dm_to = NULL;
    _dm_expected_ack = 0;
    _has_channel = false;
    _next_advert = 0;
  }

  void begin(FILESYSTEM& fs) {
    _fs = &fs;
    BaseChatMesh::begin();

    IdentityStore store(fs, "");
    if (!store.load("_main", self_id)) {
      self_id = radio_new_identity();
      int count = 0;
      while (count < 10 && (self_id.pub_key[0] == 0x00 || self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
        self_id = radio_new_identity(); count++;
      }
      store.save("_main", self_id);
    }

    loadPrefs();
    loadContacts();
    applyChannel();
    scheduleNextAdvert();
  }

  const LowPowerPrefs& prefs() const { return _prefs; }

  void sendAdvert(bool flood) {
    auto pkt = createSelfAdvert(_prefs.node_name);
    if (pkt) {
      if (flood) sendFlood(pkt, 500); else sendZeroHop(pkt, 500);
    }
    scheduleNextAdvert();
  }

  // Called after every wake-up (UART or RTC).
  void onWake() {
    // The byte that woke us from Stop2 may be corrupt; the host waits for "WAKE" before
    // sending its command, so anything already received is wake-up noise.
    while (Serial.available()) Serial.read();
    _line_len = 0;
    keepAwakeFor(LP_AWAKE_MIN_MS);
    if (_next_advert && getRTCClock()->getCurrentTime() >= _next_advert) {
      sendAdvert(true);
    }
  }

  // ms until the node must wake by itself (periodic advert), 0 = sleep until UART
  uint32_t msUntilTimedWake() {
    if (_next_advert == 0) return 0;
    uint32_t now = getRTCClock()->getCurrentTime();
    if (_next_advert <= now) return 1000;
    uint32_t secs = _next_advert - now;
    if (secs > 30UL * 24 * 3600) secs = 30UL * 24 * 3600;
    return secs * 1000;
  }

  bool canSleep() {
    if (_sleep_now) {   // host asked; still finish anything already queued for transmit
      if (_mgr->getOutboundTotal() == 0 && radio_driver.isInRecvMode()) {
        _sleep_now = false;
        _line_len = 0;
        return true;
      }
    }
    if (Serial.available()) return false;
    if (_line_len > 0) {
      if (!millisHasNowPassed(_line_started + LP_LINE_TIMEOUT_MS)) return false;
      _line_len = 0;   // stale partial line: drop it
    }
    if (!millisHasNowPassed(_stay_awake_until)) return false;
    if (_dm_to) return false;                         // waiting for ACK / retry
    if (_mgr->getOutboundTotal() > 0) return false;   // queued (incl. delayed) packets
    if (!radio_driver.isInRecvMode()) return false;   // transmit in progress
    if (radio_driver.isReceiving()) return false;     // packet on air right now
    return true;
  }

  void handleCommand(char* cmd) {
    while (*cmd == ' ') cmd++;
    char* arg = strchr(cmd, ' ');
    if (arg) { *arg++ = 0; while (*arg == ' ') arg++; } else { arg = cmd + strlen(cmd); }

    if (strcmp(cmd, "PING") == 0) {
      Serial.println("OK PONG");
    } else if (strcmp(cmd, "VER") == 0) {
      Serial.println("OK " FIRMWARE_VER_TEXT);
    } else if (strcmp(cmd, "INFO") == 0) {
      // integers only: newlib-nano printf has no float support. Name last, it may contain spaces.
      char hex[2 * PUB_KEY_SIZE + 1];
      mesh::Utils::toHex(hex, self_id.pub_key, PUB_KEY_SIZE);
      Serial.printf("OK %s %lu %lu %u %u %d %s\n", hex,
                    (unsigned long)(_prefs.freq * 1000.0f + 0.5f),   // kHz
                    (unsigned long)(_prefs.bw * 1000.0f + 0.5f),     // Hz
                    _prefs.sf, _prefs.cr, _prefs.tx_power_dbm, _prefs.node_name);
    } else if (strcmp(cmd, "TIME") == 0) {
      uint32_t secs;
      if (*arg == 0) {
        Serial.printf("OK %lu\n", (unsigned long)getRTCClock()->getCurrentTime());
      } else if (parseUint(arg, secs)) {
        getRTCClock()->setCurrentTime(secs);
        scheduleNextAdvert();
        Serial.println("OK");
      } else {
        Serial.println("ERR ARG");
      }
    } else if (strcmp(cmd, "NAME") == 0) {
      if (*arg == 0) {
        Serial.printf("OK %s\n", _prefs.node_name);
      } else {
        StrHelper::strncpy(_prefs.node_name, arg, sizeof(_prefs.node_name));
        savePrefsFile();
        Serial.println("OK");
      }
    } else if (strcmp(cmd, "CHANNEL") == 0) {   // CHANNEL <psk-base64> [name]  |  CHANNEL
      if (*arg == 0) {
        if (_has_channel) Serial.printf("OK %s\n", _prefs.channel_name);
        else Serial.println("ERR NOCHANNEL");
        return;
      }
      char* name = strchr(arg, ' ');
      if (name) { *name++ = 0; while (*name == ' ') name++; }
      LowPowerPrefs prev = _prefs;
      StrHelper::strncpy(_prefs.channel_psk, arg, sizeof(_prefs.channel_psk));
      StrHelper::strncpy(_prefs.channel_name, (name && *name) ? name : "Channel", sizeof(_prefs.channel_name));
      if (applyChannel()) {
        savePrefsFile();
        Serial.println("OK");
      } else {
        _prefs = prev;
        applyChannel();
        Serial.println("ERR KEY");   // must be base64 of a 16 or 32 byte key
      }
    } else if (strcmp(cmd, "CONTACT") == 0) {   // CONTACT <pubkey-hex64> <name>
      char* name = strchr(arg, ' ');
      if (name) { *name++ = 0; while (*name == ' ') name++; }
      uint8_t pub_key[PUB_KEY_SIZE];
      if (strlen(arg) != 2 * PUB_KEY_SIZE || !mesh::Utils::fromHex(pub_key, PUB_KEY_SIZE, arg) || !name || !*name) {
        Serial.println("ERR ARG");
        return;
      }
      ContactInfo* existing = lookupContactByPubKey(pub_key, PUB_KEY_SIZE);
      if (existing) {
        StrHelper::strncpy(existing->name, name, sizeof(existing->name));
      } else {
        ContactInfo c;
        memset(&c, 0, sizeof(c));
        c.id = mesh::Identity(pub_key);
        StrHelper::strncpy(c.name, name, sizeof(c.name));
        c.type = ADV_TYPE_CHAT;
        c.out_path_len = OUT_PATH_UNKNOWN;
        if (!addContact(c)) { Serial.println("ERR FULL"); return; }
      }
      saveContacts();
      Serial.println("OK");
    } else if (strcmp(cmd, "DELCONTACT") == 0) {
      ContactInfo* c = *arg ? findContact(arg) : NULL;
      if (!c) { Serial.println("ERR NOTFOUND"); return; }
      if (c == _dm_to) finishDM(false);
      removeContact(*c);
      saveContacts();
      Serial.println("OK");
    } else if (strcmp(cmd, "CONTACTS") == 0) {
      ContactsIterator iter = startContactsIterator();
      ContactInfo c;
      while (iter.hasNext(this, c)) {
        if (c.isEmptySlot()) continue;
        char hex[2 * PUB_KEY_SIZE + 1];
        mesh::Utils::toHex(hex, c.id.pub_key, PUB_KEY_SIZE);
        Serial.printf("CONTACT %s %s\n", hex, c.name);
      }
      Serial.println("OK");
    } else if (strcmp(cmd, "SEND") == 0) {   // SEND <text>  -> group channel
      int len = strlen(arg);
      if (!_has_channel) { Serial.println("ERR NOCHANNEL"); return; }
      if (len == 0) { Serial.println("ERR ARG"); return; }
      if (len + (int)strlen(_prefs.node_name) + 2 > MAX_TEXT_LEN) { Serial.println("ERR TOOLONG"); return; }
      if (_chan_count >= sizeof(_chan_ids) / sizeof(_chan_ids[0])) { Serial.println("ERR BUSY"); return; }
      ChannelDetails ch;
      if (!getChannel(0, ch) || !sendGroupMessage(getRTCClock()->getCurrentTimeUnique(), ch.channel, _prefs.node_name, arg, len)) {
        Serial.println("ERR SEND");
        return;
      }
      uint16_t id = _next_id++;
      _chan_ids[_chan_count++] = id;
      Serial.printf("OK %u\n", id);
    } else if (strcmp(cmd, "DM") == 0) {   // DM <name-or-key-prefix> <text>
      char* text = strchr(arg, ' ');
      if (text) { *text++ = 0; while (*text == ' ') text++; }
      if (!text || !*text) { Serial.println("ERR ARG"); return; }
      if (_dm_to) { Serial.println("ERR BUSY"); return; }
      if (strlen(text) > MAX_TEXT_LEN) { Serial.println("ERR TOOLONG"); return; }
      ContactInfo* to = findContact(arg);
      if (!to) { Serial.println("ERR NOTFOUND"); return; }
      _dm_to = to;
      StrHelper::strncpy(_dm_text, text, sizeof(_dm_text));
      _dm_timestamp = getRTCClock()->getCurrentTimeUnique();
      _dm_attempt = 0;
      _dm_id = _next_id++;
      Serial.printf("OK %u\n", _dm_id);
      sendDMAttempt();
    } else if (strcmp(cmd, "ADVERT") == 0) {   // ADVERT [ZERO]
      sendAdvert(strcmp(arg, "ZERO") != 0);
      Serial.println("OK");
    } else if (strcmp(cmd, "SET") == 0) {
      char* val = strchr(arg, ' ');
      if (val) { *val++ = 0; while (*val == ' ') val++; }
      uint32_t n;
      if (!val || !*val) {
        Serial.println("ERR ARG");
      } else if (strcmp(arg, "RXWIN") == 0 && parseUint(val, n) && n <= 60000) {
        _prefs.rx_window_ms = n;
        savePrefsFile();
        Serial.println("OK");
      } else if (strcmp(arg, "ADVINT") == 0 && parseUint(val, n) && n <= 720) {
        _prefs.advert_hours = n;
        savePrefsFile();
        scheduleNextAdvert();
        Serial.println("OK");
      } else if (strcmp(arg, "TX") == 0) {
        int dbm = atoi(val);
        if (dbm < -9 || dbm > 22) { Serial.println("ERR ARG"); return; }
        _prefs.tx_power_dbm = dbm;
        radio_driver.setTxPower(dbm);
        savePrefsFile();
        Serial.println("OK");
      } else if (strcmp(arg, "RADIO") == 0) {   // SET RADIO <freq>,<bw>,<sf>,<cr>
        // parsed with strtod/strtol: newlib-nano scanf has no float support
        char* p = val;
        float f = strtod(p, &p);
        float bw = (*p == ',') ? strtod(p + 1, &p) : 0;
        int sf = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 0;
        int cr = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 0;
        if (*p != 0 || f < 150 || f > 960 || bw < 7 || bw > 500 || sf < 5 || sf > 12 || cr < 5 || cr > 8) {
          Serial.println("ERR ARG");
          return;
        }
        _prefs.freq = f; _prefs.bw = bw; _prefs.sf = sf; _prefs.cr = cr;
        radio_driver.setParams(f, bw, sf, cr);
        savePrefsFile();
        Serial.println("OK");
      } else {
        Serial.println("ERR ARG");
      }
    } else if (strcmp(cmd, "SLEEP") == 0) {
      Serial.println("OK");
      finishDM(false);   // a DM still waiting for its ACK is reported as FAIL
      _sleep_now = true;
    } else if (strcmp(cmd, "REBOOT") == 0) {
      Serial.println("OK");
      Serial.flush();
      board.reboot();
    } else {
      Serial.println("ERR CMD");
    }
  }

  void loop() {
    BaseChatMesh::loop();
    checkDMTimeout();

    while (Serial.available()) {
      char c = Serial.read();
      keepAwakeFor(LP_AWAKE_MIN_MS);
      if (c == '\r' || c == '\n') {
        if (_line_len > 0) {
          _line[_line_len] = 0;
          _line_len = 0;
          handleCommand(_line);
        }
      } else if (c >= 0x20 && c < 0x7F) {   // printable ASCII only; wake-up noise is ignored
        if (_line_len == 0) _line_started = _ms->getMillis();
        if (_line_len < (int)sizeof(_line) - 1) {
          _line[_line_len++] = c;
        } else {
          _line_len = 0;
          Serial.println("ERR TOOLONG");
        }
      }
    }
  }
};

StdRNG fast_rng;
SimpleMeshTables tables;
STM32RTCClock hw_clock;
LowPowerNode the_mesh(radio_driver, fast_rng, hw_clock, tables);

static void onUartWake() { }   // nothing to do here: loop() reads the bytes

static void enterSleep() {
  uint32_t ms = the_mesh.msUntilTimedWake();
  Serial.println("SLEEP");
  Serial.flush();
  radio_driver.sleep();          // RadioLib also switches the RF switch to OFF
  LowPower.deepSleep(ms);        // Stop2 until an LPUART byte or the RTC alarm (ms = 0: UART only)
  Serial.println("WAKE");
  the_mesh.onWake();
}

void setup() {
  Serial.begin(LP_UART_BAUD);
  board.begin();

#if defined(DUAL_CORE)
  // The CM0+ core is never started. Let it allow the deepest mode, otherwise it can
  // keep the whole system out of Stop2 (the Low Power library only does this on STM32WB).
  LL_C2_PWR_SetPowerMode(LL_PWR_MODE_SHUTDOWN);
#endif

  hw_clock.begin();      // hardware RTC on LSE, must come before LowPower uses it
  LowPower.begin();
  LowPower.enableWakeupFrom(&Serial, onUartWake);

  if (!radio_init()) {
    Serial.println("ERR RADIO");
    while (1) LowPower.deepSleep();
  }
  fast_rng.begin(radio_driver.getRngSeed());

  InternalFS.begin();
  the_mesh.begin(InternalFS);

  radio_driver.setParams(the_mesh.prefs().freq, the_mesh.prefs().bw, the_mesh.prefs().sf, the_mesh.prefs().cr);
  radio_driver.setTxPower(the_mesh.prefs().tx_power_dbm);

  Serial.printf("READY %s\n", the_mesh.prefs().node_name);

#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendAdvert(true);
#endif
  the_mesh.onWake();
}

void loop() {
  the_mesh.loop();
  if (the_mesh.canSleep()) {
    enterSleep();
  } else {
    __WFI();   // idle the CPU until the next interrupt (SysTick <= 1 ms, radio, UART)
  }
}
