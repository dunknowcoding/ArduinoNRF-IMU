#pragma once
#include "Arduino.h"
#include <deque>
#include <vector>

class TwoWire {
  struct Packet {
    uint8_t channel;
    std::vector<uint8_t> payload;
  };
  std::deque<Packet> packets_;
  std::deque<uint8_t> received_;
  std::vector<uint8_t> sent_;
  size_t offset_ = 0;
public:
  void queue(uint8_t channel, const std::vector<uint8_t>& payload) {
    packets_.push_back({channel, payload});
  }
  void begin() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t) { sent_.clear(); }
  size_t write(uint8_t value) { sent_.push_back(value); return 1; }
  size_t write(const uint8_t* values, size_t length) {
    sent_.insert(sent_.end(), values, values + length);
    return length;
  }
  uint8_t endTransmission() {
    if (sent_.size() < 5) return 0;
    if (sent_[2] == 1 && sent_[4] == 1) queue(1, {1});
    if (sent_[2] == 2 && sent_[4] == 0xF9) {
      std::vector<uint8_t> product(16, 0);
      product[0] = 0xF8;
      queue(2, product);
    }
    if (sent_[2] == 2 && sent_[4] == 0xFD && sent_[5] == 5)
      queue(3, {0xFB,0,0,0,0,1,0,0,0,0,0,0,0,0,0});
    return 0;
  }
  uint8_t requestFrom(uint8_t, uint8_t length, uint8_t) {
    received_.clear();
    if (packets_.empty()) return 0;
    const auto& p = packets_.front();
    const size_t packetLength = p.payload.size() + 4;
    received_ = {static_cast<uint8_t>(packetLength), static_cast<uint8_t>(packetLength >> 8), p.channel, 0};
    if (length == 4) return 4;
    for (uint8_t j = 4; j < length; ++j) received_.push_back(p.payload.at(offset_++));
    if (offset_ == p.payload.size()) { packets_.pop_front(); offset_ = 0; }
    return length;
  }
  int read() {
    if (received_.empty()) return -1;
    int value = received_.front();
    received_.pop_front();
    return value;
  }
};
extern TwoWire Wire;
