// Copyright (c) Johan Böhlin
// SPDX-License-Identifier: GPL-2.0-or-later OR GPL-3.0-or-later

#include "Ieee802154.h"
#include <algorithm>
#include <cstring>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/queue.h>
#include <nvs.h>
#include <nvs_flash.h>

using namespace Ieee802154Internal;

static QueueHandle_t __ieee802154_receive_queue = nullptr;
static uint8_t __ieee802154_receive_queue_size = 0;
static std::atomic<uint32_t> __ieee802154_dropped_frames{0};
static QueueHandle_t __ieee802154_transmit_queue = nullptr;
static QueueHandle_t __ieee802154_ed_queue = nullptr;

#ifndef IEEE802154_USE_CALLBACKS
void esp_ieee802154_transmit_done(const uint8_t *frame, const uint8_t *ack,
                                  esp_ieee802154_frame_info_t *ack_frame_info) {
  Ieee802154::ieee802154_transmit_done_cb(frame, ack, ack_frame_info);
}

void esp_ieee802154_receive_done(uint8_t *frame, esp_ieee802154_frame_info_t *frame_info) {
  Ieee802154::ieee802154_receive_done_cb(frame, frame_info);
}

void esp_ieee802154_transmit_failed(const uint8_t *frame, esp_ieee802154_tx_error_t error) {
  Ieee802154::ieee802154_transmit_failed_cb(frame, error);
}

void esp_ieee802154_energy_detect_done(int8_t power) { Ieee802154::ieee802154_energy_detect_done_cb(power); }
#endif

void IRAM_ATTR Ieee802154::ieee802154_receive_done_cb(uint8_t *raw_frame, esp_ieee802154_frame_info_t *frame_info) {
  ReceivedFrame received_frame;
  received_frame.frame_info = *frame_info;

  bool ok = false;
  if (frame_info->process) {
    ok = parseFrame(raw_frame, &received_frame);
  }

  esp_ieee802154_receive_handle_done(raw_frame);

  if (ok && __ieee802154_receive_queue != nullptr) {
    auto xHigherPriorityTaskWoken = pdFALSE;
    auto result = xQueueSendFromISR(__ieee802154_receive_queue, &received_frame, &xHigherPriorityTaskWoken);
    if (result != pdPASS) {
      __ieee802154_dropped_frames.fetch_add(1, std::memory_order_relaxed);
    } else if (xHigherPriorityTaskWoken == pdTRUE) {
      portYIELD_FROM_ISR();
    }
  }
}

void IRAM_ATTR Ieee802154::ieee802154_receive_sfd_done_cb(void) {}

void IRAM_ATTR Ieee802154::ieee802154_transmit_done_cb(const uint8_t *frame, const uint8_t *ack,
                                                       esp_ieee802154_frame_info_t *ack_frame_info) {
  TxResult transmit_result;
  transmit_result.pending = false;
  transmit_result.error = ESP_IEEE802154_TX_ERR_NONE;

  // An immediate ACK frame in 802.15.4 is 5 bytes: length (1), FCF (2), sequence number (1), FCS (2).
  // The frame_pending bit is bit 4 of the first FCF byte (ack[1]).
  // ESP-IDF requires the ACK buffer to be released once handled. Otherwise each acknowledged transmit permanently
  // consumes one of the RX buffers, and once all are used, every received frame is silently dropped.
  if (ack != nullptr) {
    if (ack[0] >= 3) {
      auto *fcf = reinterpret_cast<const Ieee802154Specification::FrameControlField *>(ack + 1);
      transmit_result.pending = fcf->frame_pending;
    }
    if (ack_frame_info != nullptr) {
      transmit_result.ack_rssi = ack_frame_info->rssi;
      transmit_result.ack_lqi = ack_frame_info->lqi;
    }
    esp_ieee802154_receive_handle_done(ack);
  }

  if (__ieee802154_transmit_queue != nullptr) {
    auto xHigherPriorityTaskWoken = pdFALSE;
    auto result = xQueueSendFromISR(__ieee802154_transmit_queue, &transmit_result, &xHigherPriorityTaskWoken);
    if (result != pdFAIL && xHigherPriorityTaskWoken == pdTRUE) {
      portYIELD_FROM_ISR();
    }
  }
}

void IRAM_ATTR Ieee802154::ieee802154_transmit_failed_cb(const uint8_t *frame, esp_ieee802154_tx_error_t error) {
  TxResult transmit_result;
  transmit_result.error = error;

  if (__ieee802154_transmit_queue != nullptr) {
    auto xHigherPriorityTaskWoken = pdFALSE;
    auto result = xQueueSendFromISR(__ieee802154_transmit_queue, &transmit_result, &xHigherPriorityTaskWoken);
    if (result != pdFAIL && xHigherPriorityTaskWoken == pdTRUE) {
      portYIELD_FROM_ISR();
    }
  }
}

void IRAM_ATTR Ieee802154::ieee802154_transmit_sfd_done_cb(uint8_t *frame) {}

void IRAM_ATTR Ieee802154::ieee802154_energy_detect_done_cb(int8_t power) {
  if (__ieee802154_ed_queue != nullptr) {
    auto xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(__ieee802154_ed_queue, &power, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) {
      portYIELD_FROM_ISR();
    }
  }
}

esp_err_t IRAM_ATTR Ieee802154::ieee802154_enh_ack_generator_cb(uint8_t *frame, esp_ieee802154_frame_info_t *frame_info,
                                                                uint8_t *enhack_frame) {
  // TODO(johboh): Figure out how to use this one to send pending ACKs without needing the additional data request.
  return ESP_OK;
}

Ieee802154::Ieee802154(Configuration configuration, OnMessage on_message, OnDataRequest on_data_request)
    : _on_message(on_message), _configuration(configuration), _sequence_number(configuration.initial_sequence_number),
      _on_data_request(on_data_request) {
  loadDeviceMac();
}

void Ieee802154::loadDeviceMac() {
  uint8_t mac[8];
  esp_read_mac(mac, ESP_MAC_IEEE802154);
  _device_mac = Ieee802154::macToMac(mac);
  for (int i = 0; i < 8; i++) {
    _device_mac_le[i] = mac[7 - i];
  }
}

Ieee802154::~Ieee802154() { teardown(); }

void Ieee802154::cbTask(void *pvParameters) {
  Ieee802154 *_this = (Ieee802154 *)pvParameters;

  while (_this->_running.load(std::memory_order_acquire)) {
    ReceivedFrame received_message;
    if (__ieee802154_receive_queue == nullptr) {
      vTaskDelay(10 / portTICK_PERIOD_MS);
      continue;
    }
    auto rx_result = xQueueReceive(__ieee802154_receive_queue, &received_message, 100 / portTICK_PERIOD_MS);
    if (rx_result == pdPASS) {
      if (!_this->_running.load(std::memory_order_acquire)) {
        break;
      }

      if (received_message.frame_info.process) {
        OnPromiscuousFrame on_prom_cb;
        {
          std::lock_guard<std::mutex> lock(_this->_rx_mutex);
          on_prom_cb = _this->_on_promiscuous_frame;
        }
        if (on_prom_cb) {
          PromiscuousFrame pframe{};
          pframe.channel = received_message.frame_info.channel;
          pframe.rssi = received_message.frame_info.rssi;
          pframe.lqi = received_message.frame_info.lqi;
          pframe.frame_type = received_message.fcf.frame_type;
          pframe.sequence_number = received_message.sequence_number;
          pframe.dst_pan = received_message.dst_pan;
          pframe.src_pan = received_message.with_src_pan ? received_message.src_pan : received_message.dst_pan;
          pframe.dest_addr_mode = received_message.fcf.dest_addr_mode;
          pframe.src_addr_mode = received_message.fcf.src_addr_mode;
          if (received_message.fcf.dest_addr_mode == 0x2) {
            pframe.dst_addr = Ieee802154::macToShort(received_message.dst_addr);
          } else if (received_message.fcf.dest_addr_mode == 0x3) {
            pframe.dst_addr = Ieee802154::macToMacLE(received_message.dst_addr);
          }
          if (received_message.fcf.src_addr_mode == 0x2) {
            pframe.src_addr = Ieee802154::macToShort(received_message.src_addr);
          } else if (received_message.fcf.src_addr_mode == 0x3) {
            pframe.src_addr = Ieee802154::macToMacLE(received_message.src_addr);
          }
          pframe.payload_size = std::min(received_message.data_length, (uint8_t)sizeof(pframe.payload));
          memcpy(pframe.payload, received_message.data, pframe.payload_size);
          on_prom_cb(pframe);
        }
      }

      // Accept frames for us specifically, or broadcast (16-bit short or 64-bit extended).
      // This is also done in hardware, but this is future preparation for promiscuous mode.
      auto destination_address = Ieee802154::macToMacLE(received_message.dst_addr);
      auto destination_address_short = Ieee802154::macToShort(received_message.dst_addr);
      auto is_extended_origin = received_message.fcf.src_addr_mode == 0x03;
      auto is_extended_unicast =
          received_message.fcf.dest_addr_mode == 0x3 && destination_address == _this->_device_mac;
      auto is_short_broadcast =
          received_message.fcf.dest_addr_mode == 0x2 && destination_address_short == __UINT16_MAX__;
      auto is_extended_broadcast = received_message.fcf.dest_addr_mode == 0x3 && destination_address == UINT64_MAX;

      if (is_short_broadcast) {
        destination_address = UINT64_MAX;
      }

      if (received_message.frame_info.process && is_extended_origin &&
          (is_extended_unicast || is_short_broadcast || is_extended_broadcast)) {
        auto source_address = Ieee802154::macToMacLE(received_message.src_addr);
        if (received_message.fcf.frame_type == 0x03 && received_message.data_length >= 1 &&
            received_message.data[0] == 0x04) {
          // We got a MAC command frame with a "Data Request".
          OnDataRequest on_data_request_cb;
          {
            std::lock_guard<std::mutex> lock(_this->_rx_mutex);
            on_data_request_cb = _this->_on_data_request;
          }
          if (on_data_request_cb) {
            DataRequest request = {
                .ieee802154 = *_this,
                .source_address = source_address,
                .rssi = received_message.frame_info.rssi,
                .lqi = received_message.frame_info.lqi,
            };
            on_data_request_cb(request);
          }
        } else {
          bool is_duplicate = false;
          {
            std::lock_guard<std::mutex> lock(_this->_rx_mutex);
            auto last_processed = _this->_last_processed_sequence_number.find(source_address);
            if (last_processed != _this->_last_processed_sequence_number.end() &&
                last_processed->second == received_message.sequence_number) {
              is_duplicate = true;
            } else {
              // Cap to prevent unbounded map growth
              if (_this->_last_processed_sequence_number.size() >= 128) {
                _this->_last_processed_sequence_number.erase(_this->_last_processed_sequence_number.begin());
              }
              _this->_last_processed_sequence_number[source_address] = received_message.sequence_number;
            }
          }

          if (is_duplicate) {
            ESP_LOGW(Ieee802154Log::TAG, "Already processed this sequence number %d", received_message.sequence_number);
          } else {
            OnMessage on_message_cb;
            {
              std::lock_guard<std::mutex> lock(_this->_rx_mutex);
              on_message_cb = _this->_on_message;
            }
            if (on_message_cb) {
              Ieee802154::Message message = {
                  .ieee802154 = *_this,
                  .source_address = source_address,
                  .destination_address = destination_address,
                  .payload_size = std::min(received_message.data_length, (uint8_t)sizeof(message.payload)),
                  .rssi = received_message.frame_info.rssi,
                  .lqi = received_message.frame_info.lqi,
              };
              memcpy(message.payload, received_message.data, message.payload_size);
              on_message_cb(message);
            }
          }
        }
      }
    }
  }
  _this->cbTaskHandle = nullptr;
  _this->_task_running.store(false, std::memory_order_release);
  vTaskDelete(NULL);
}

void Ieee802154::printState() {
  auto state = esp_ieee802154_get_state();
  switch (state) {
  case ESP_IEEE802154_RADIO_DISABLE:
    ESP_LOGI(Ieee802154Log::TAG, "802.15.4 radio state: disabled");
    break;
  case ESP_IEEE802154_RADIO_IDLE:
    ESP_LOGI(Ieee802154Log::TAG, "802.15.4 radio state: idle");
    break;
  case ESP_IEEE802154_RADIO_SLEEP:
    ESP_LOGI(Ieee802154Log::TAG, "802.15.4 radio state: sleep");
    break;
  case ESP_IEEE802154_RADIO_RECEIVE:
    ESP_LOGI(Ieee802154Log::TAG, "802.15.4 radio state: receive");
    break;
  case ESP_IEEE802154_RADIO_TRANSMIT:
    ESP_LOGI(Ieee802154Log::TAG, "802.15.4 radio state: transmit");
    break;
  }
}

void Ieee802154::initializeNvs() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
}

bool Ieee802154::initialize(bool initialize_nvs) {
  if (_initialized.load(std::memory_order_acquire)) {
    ESP_LOGE(Ieee802154Log::TAG, "Already initialized.");
    return false;
  }

  if (initialize_nvs) {
    initializeNvs();
  }

  // Read the address again: a global instance is constructed before app_main(), so before the application
  // could change the IEEE 802.15.4 address with esp_iface_mac_addr_set().
  loadDeviceMac();

  // The radio is disabled here, so no callback can use the queue while it is replaced.
  auto receive_queue_size = std::max(_configuration.receive_queue_size, (uint8_t)1);
  if (__ieee802154_receive_queue != nullptr && __ieee802154_receive_queue_size != receive_queue_size) {
    vQueueDelete(__ieee802154_receive_queue);
    __ieee802154_receive_queue = nullptr;
  }
  if (__ieee802154_receive_queue == nullptr) {
    __ieee802154_receive_queue = xQueueCreate(receive_queue_size, sizeof(ReceivedFrame));
    __ieee802154_receive_queue_size = receive_queue_size;
  } else {
    xQueueReset(__ieee802154_receive_queue);
  }

  if (__ieee802154_transmit_queue == nullptr) {
    __ieee802154_transmit_queue = xQueueCreate(10, sizeof(TxResult));
  } else {
    xQueueReset(__ieee802154_transmit_queue);
  }

  if (__ieee802154_ed_queue == nullptr) {
    __ieee802154_ed_queue = xQueueCreate(4, sizeof(int8_t));
  } else {
    xQueueReset(__ieee802154_ed_queue);
  }

#ifdef IEEE802154_USE_CALLBACKS
  ESP_ERROR_CHECK(esp_ieee802154_event_callback_list_register({
      .rx_done_cb = ieee802154_receive_done_cb,
      .rx_sfd_done_cb = ieee802154_receive_sfd_done_cb,
      .tx_done_cb = ieee802154_transmit_done_cb,
      .tx_failed_cb = ieee802154_transmit_failed_cb,
      .tx_sfd_done_cb = ieee802154_transmit_sfd_done_cb,
      .ed_done_cb = ieee802154_energy_detect_done_cb,
      .enh_ack_generator_cb = ieee802154_enh_ack_generator_cb,
  }));
#endif

  ESP_ERROR_CHECK(esp_ieee802154_enable());

  // Apply the channel directly: setChannel() is a no-op until _initialized is set at the end of this function.
  _configuration.channel = std::clamp(_configuration.channel, (uint8_t)11, (uint8_t)26);
  ESP_ERROR_CHECK(esp_ieee802154_set_channel(_configuration.channel));

  ESP_ERROR_CHECK(esp_ieee802154_set_panid(_configuration.pan_id));

  ESP_ERROR_CHECK(esp_ieee802154_set_pending_mode(ESP_IEEE802154_AUTO_PENDING_ENHANCED));

  ESP_ERROR_CHECK(esp_ieee802154_set_txpower(_configuration.tx_power));

  ESP_ERROR_CHECK(esp_ieee802154_set_extended_address(_device_mac_le));
  ESP_ERROR_CHECK(esp_ieee802154_set_promiscuous(_configuration.promiscuous_mode));
  ESP_ERROR_CHECK(esp_ieee802154_set_coordinator(false));

  if (_on_message || _on_data_request || _on_promiscuous_frame || _configuration.promiscuous_mode) {
    ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(true));
    ESP_ERROR_CHECK(esp_ieee802154_receive());
  }

  _running.store(true, std::memory_order_release);
  _task_running.store(true, std::memory_order_release);

  auto task_result = xTaskCreate(cbTask, "cbTask", 8192, this, 20, &cbTaskHandle);
  if (task_result != pdPASS) {
    ESP_LOGE(Ieee802154Log::TAG, "Failed to create callback dispatcher task (%d)", (int)task_result);
    cbTaskHandle = nullptr;
    _running.store(false, std::memory_order_release);
    _task_running.store(false, std::memory_order_release);
    _initialized.store(false, std::memory_order_release);

    ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(false));
    ESP_ERROR_CHECK(esp_ieee802154_sleep());
    ESP_ERROR_CHECK(esp_ieee802154_disable());
#ifdef IEEE802154_USE_CALLBACKS
    ESP_ERROR_CHECK(esp_ieee802154_event_callback_list_unregister());
#endif
    if (__ieee802154_receive_queue != nullptr) {
      xQueueReset(__ieee802154_receive_queue);
    }
    if (__ieee802154_transmit_queue != nullptr) {
      xQueueReset(__ieee802154_transmit_queue);
    }
    if (__ieee802154_ed_queue != nullptr) {
      xQueueReset(__ieee802154_ed_queue);
    }
    return false;
  }

  _initialized.store(true, std::memory_order_release);
  printState();
  return true;
}

void Ieee802154::teardown() {
  std::lock_guard<std::mutex> send_lock(_send_mutex);
  if (!_initialized.load(std::memory_order_acquire)) {
    return;
  }

  _initialized.store(false, std::memory_order_release);
  _running.store(false, std::memory_order_release);

  ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(false));
  ESP_ERROR_CHECK(esp_ieee802154_sleep());
  ESP_ERROR_CHECK(esp_ieee802154_disable());

#ifdef IEEE802154_USE_CALLBACKS
  ESP_ERROR_CHECK(esp_ieee802154_event_callback_list_unregister());
#endif

  // Unblock cbTask if waiting on the receive queue so it can terminate promptly
  if (__ieee802154_receive_queue != nullptr) {
    ReceivedFrame wake_frame{};
    wake_frame.frame_info.process = false;
    xQueueSend(__ieee802154_receive_queue, &wake_frame, 0);
  }

  // Wait briefly for cbTask to finish and self-terminate without holding _rx_mutex
  if (cbTaskHandle != nullptr && xTaskGetCurrentTaskHandle() != cbTaskHandle) {
    int wait_ms = 0;
    while (_task_running.load(std::memory_order_acquire) && wait_ms < 200) {
      vTaskDelay(10 / portTICK_PERIOD_MS);
      wait_ms += 10;
    }
    if (_task_running.load(std::memory_order_acquire) && cbTaskHandle != nullptr) {
      vTaskDelete(cbTaskHandle);
      cbTaskHandle = nullptr;
      _task_running.store(false, std::memory_order_release);
    }
  }

  std::lock_guard<std::mutex> rx_lock(_rx_mutex);
  if (__ieee802154_receive_queue != nullptr) {
    xQueueReset(__ieee802154_receive_queue);
  }
  if (__ieee802154_transmit_queue != nullptr) {
    xQueueReset(__ieee802154_transmit_queue);
  }
  if (__ieee802154_ed_queue != nullptr) {
    xQueueReset(__ieee802154_ed_queue);
  }
  _last_processed_sequence_number.clear();
}

Ieee802154::BroadcastResult Ieee802154::broadcast(const uint8_t *payload, uint8_t payload_size, uint8_t retries) {
  std::lock_guard<std::mutex> lock(_send_mutex);
  if (!_initialized) {
    return {BroadcastResult::Failure};
  }
  if (payload_size > 104 || (payload == nullptr && payload_size > 0)) {
    ESP_LOGE(Ieee802154Log::TAG, "Invalid payload (size %u > 104 or null pointer)", payload_size);
    return {BroadcastResult::Failure};
  }

  auto total_length = calculateBroadcastFrameLength(payload_size);
  uint8_t frame_buffer[total_length];
  buildBroadcastFrame(frame_buffer, 0x01 /* frame type = Data Frame */, payload, payload_size);

  TransmitStatus status{};
  auto result = transmitWithRetries(frame_buffer, true /* cca */, retries, &status);
  bool ok = result == InternalTransmitResult::Success || result == InternalTransmitResult::SuccessWithPending;
  return {ok ? BroadcastResult::Success : BroadcastResult::Failure, status};
}

Ieee802154::TransmitResult Ieee802154::transmit(uint64_t destination_mac, const uint8_t *payload, uint8_t payload_size,
                                                uint8_t retries) {
  std::lock_guard<std::mutex> lock(_send_mutex);
  if (!_initialized) {
    return {TransmitResult::Failure};
  }
  if (payload_size > 104 || (payload == nullptr && payload_size > 0)) {
    ESP_LOGE(Ieee802154Log::TAG, "Invalid payload (size %u > 104 or null pointer)", payload_size);
    return {TransmitResult::Failure};
  }

  auto total_length = calculateFrameLength(payload_size);
  uint8_t frame_buffer[total_length];
  buildFrame(frame_buffer, 0x01 /* frame type = Data Frame */, destination_mac, payload, payload_size);

  TransmitStatus status{};
  auto result = transmitWithRetries(frame_buffer, true /* cca */, retries, &status);
  switch (result) {
  case InternalTransmitResult::Success:
    return {TransmitResult::Success, status};
  case InternalTransmitResult::SuccessWithPending:
    return {TransmitResult::SuccessWithPending, status};
  default:
    return {TransmitResult::Failure, status};
  }
}

Ieee802154::DataRequestResult Ieee802154::dataRequest(uint64_t destination_mac, uint8_t retries) {
  std::lock_guard<std::mutex> lock(_send_mutex);
  if (!_initialized) {
    return {DataRequestResult::Failure};
  }

  auto total_length = calculateFrameLength(1);
  uint8_t frame_buffer[total_length];
  uint8_t payload[1] = {0x04}; // data request
  buildFrame(frame_buffer, 0x03 /* frame type = MAC Command Frame */, destination_mac, payload, 1);

  TransmitStatus status{};
  auto result = transmitWithRetries(frame_buffer, true /* cca */, retries, &status);
  switch (result) {
  case InternalTransmitResult::SuccessWithPending:
    return {DataRequestResult::DataAvailable, status};
  case InternalTransmitResult::Success:
    return {DataRequestResult::NoDataAvailable, status};
  default:
    break;
  }
  return {DataRequestResult::Failure, status};
}

uint8_t Ieee802154::calculateFrameLength(uint8_t payload_size) {
  uint8_t mac_hdr_length = sizeof(Ieee802154Specification::Frame);
  uint8_t total_length = mac_hdr_length + payload_size + 2; // +2 for FCS
  return total_length;
}

uint8_t Ieee802154::calculateBroadcastFrameLength(uint8_t payload_size) {
  uint8_t mac_hdr_length = sizeof(Ieee802154Specification::BroadcastFrame);
  uint8_t total_length = mac_hdr_length + payload_size + 2; // +2 for FCS
  return total_length;
}

void Ieee802154::buildFrame(uint8_t *frame_buffer, uint8_t frame_type, uint64_t destination_mac, const uint8_t *payload,
                            uint8_t payload_size) {
  auto *frame = reinterpret_cast<Ieee802154Specification::Frame *>(frame_buffer);

  // Populate the frame fields
  auto total_length = calculateFrameLength(payload_size);
  frame->length = total_length - 1; // Exclude the length field itself
  frame->fcf = (Ieee802154Specification::FrameControlField){
      .frame_type = frame_type,
      .security_enabled = 0,
      .frame_pending = 0,
      .ack_request = (uint16_t)(destination_mac != UINT64_MAX ? 1 : 0), // Turned off ACK for broadcast
      .pan_id_compression = 1,
      .reserved = 0,
      .sequence_number_suppression = 0,
      .ie_list_present = 0,
      .dest_addr_mode = 0x3, // 64-bit
      .frame_version = 0x1,  // IEEE 802.15.4-2006
      .src_addr_mode = 0x3,  // 64-bit
  };
  frame->sequence_number = ++_sequence_number;
  // We stay within same PAN
  frame->destination_pan_id = _configuration.pan_id;
  frame->destination_mac = destination_mac;

  memcpy(&frame->source_mac, _device_mac_le, sizeof(frame->source_mac));

  // Copy the payload
  memcpy(frame->payload, payload, payload_size);
}

void Ieee802154::buildBroadcastFrame(uint8_t *frame_buffer, uint8_t frame_type, const uint8_t *payload,
                                     uint8_t payload_size) {
  auto *frame = reinterpret_cast<Ieee802154Specification::BroadcastFrame *>(frame_buffer);

  // Populate the frame fields
  auto total_length = calculateBroadcastFrameLength(payload_size);
  frame->length = total_length - 1; // Exclude the length field itself
  frame->fcf = (Ieee802154Specification::FrameControlField){
      .frame_type = frame_type,
      .security_enabled = 0,
      .frame_pending = 0,
      .ack_request = 0, // Broadcast cannot be acked
      .pan_id_compression = 1,
      .reserved = 0,
      .sequence_number_suppression = 0,
      .ie_list_present = 0,
      .dest_addr_mode = 0x2, // 16-bit
      .frame_version = 0x1,  // IEEE 802.15.4-2006
      .src_addr_mode = 0x3,  // 64-bit
  };
  frame->sequence_number = ++_sequence_number;
  frame->destination_pan_id = _configuration.pan_id; // Intra-PAN broadcast
  frame->destination_mac = 0xFFFF;                   // Broadcast

  memcpy(&frame->source_mac, _device_mac_le, sizeof(frame->source_mac));

  // Copy the payload
  memcpy(frame->payload, payload, payload_size);
}

Ieee802154::InternalTransmitResult Ieee802154::transmitWithRetries(uint8_t *frame, bool cca, uint8_t max_retries,
                                                                   TransmitStatus *out_status) {
  TransmitStatus status{};
  TxResult tx_result{};
  uint16_t attempts = 1;
  uint16_t errors = 0;

  auto result = transmitInternal(frame, cca, &tx_result);
  while (result != InternalTransmitResult::Success && result != InternalTransmitResult::SuccessWithPending) {
    errors++;
    status.last_error = tx_result.error;
    switch (result) {
    case InternalTransmitResult::AckNotReceived:
      status.no_ack++;
      break;
    case InternalTransmitResult::ChannelIsBusy:
      if (tx_result.error == ESP_IEEE802154_TX_ERR_CCA_BUSY) {
        status.cca_busy++;
      } else {
        status.aborted++;
      }
      break;
    case InternalTransmitResult::Timeout:
      status.timeouts++;
      break;
    default:
      break;
    }
    if (attempts > max_retries) {
      break;
    }
    vTaskDelay((10 + attempts) / portTICK_PERIOD_MS);
    attempts++;
    result = transmitInternal(frame, cca, &tx_result);
  }

  status.attempts = attempts;
  status.errors = errors;
  if (result == InternalTransmitResult::Success || result == InternalTransmitResult::SuccessWithPending) {
    status.ack_rssi = tx_result.ack_rssi;
    status.ack_lqi = tx_result.ack_lqi;
  }
  if (out_status != nullptr) {
    *out_status = status;
  }
  return result;
}

Ieee802154::InternalTransmitResult Ieee802154::transmitInternal(uint8_t *frame, bool cca, TxResult *out_tx_result) {
  if (__ieee802154_transmit_queue != nullptr) {
    xQueueReset(__ieee802154_transmit_queue);
  }
  if (__ieee802154_ed_queue != nullptr) {
    xQueueReset(__ieee802154_ed_queue);
  }
  ESP_ERROR_CHECK(esp_ieee802154_transmit(frame, cca));

  TxResult transmit_result;
  // TODO(johboh): move timeout to config
  auto tx_result = __ieee802154_transmit_queue != nullptr
                       ? xQueueReceive(__ieee802154_transmit_queue, &transmit_result, 1000 / portTICK_PERIOD_MS)
                       : pdFAIL;
  if (tx_result == pdPASS) {
    if (out_tx_result != nullptr) {
      *out_tx_result = transmit_result;
    }
    switch (transmit_result.error) {
    case ESP_IEEE802154_TX_ERR_NONE:
      return transmit_result.pending ? InternalTransmitResult::SuccessWithPending : InternalTransmitResult::Success;
      break;
    case ESP_IEEE802154_TX_ERR_NO_ACK:
      ESP_LOGE(Ieee802154Log::TAG, "Transmit Result: no ack");
      return InternalTransmitResult::AckNotReceived;
      break;
    case ESP_IEEE802154_TX_ERR_INVALID_ACK:
      ESP_LOGE(Ieee802154Log::TAG, "Transmit Result: invalid ack");
      return InternalTransmitResult::AckNotReceived;
      break;
    case ESP_IEEE802154_TX_ERR_CCA_BUSY:
      ESP_LOGE(Ieee802154Log::TAG, "Transmit Result: channel is busy");
      return InternalTransmitResult::ChannelIsBusy;
      break;
    case ESP_IEEE802154_TX_ERR_ABORT:
      ESP_LOGE(Ieee802154Log::TAG, "Transmit Result: abort");
      return InternalTransmitResult::ChannelIsBusy;
      break;
    default:
      ESP_LOGE(Ieee802154Log::TAG, "Transmit Result: %d", transmit_result.error);
      break;
    }
  } else {
    if (out_tx_result != nullptr) {
      out_tx_result->error = ESP_IEEE802154_TX_ERR_ABORT;
    }
    ESP_LOGE(Ieee802154Log::TAG, "Transmit Result: timeout");
    return InternalTransmitResult::Timeout; // Timeout.
  }

  return InternalTransmitResult::Unknown;
}

void Ieee802154::setPending(uint64_t mac) {
  // Convert canonical 64-bit MAC (e.g. 0xe4b323fffe926d10) to little-endian byte array
  // (LSB at index 0) as expected by esp_ieee802154_add_pending_addr and OTA frames.
  uint8_t mac_array[8];
  for (int i = 0; i < 8; ++i) {
    mac_array[i] = (mac >> (i * 8)) & 0xFF;
  }
  esp_err_t err = esp_ieee802154_add_pending_addr(mac_array, false);
  if (err != ESP_OK) {
    ESP_LOGE(Ieee802154Log::TAG, "Failed to add pending address: %s", esp_err_to_name(err));
  }
}

void Ieee802154::clearPending(uint64_t mac) {
  // Convert canonical 64-bit MAC (e.g. 0xe4b323fffe926d10) to little-endian byte array
  // (LSB at index 0) as expected by esp_ieee802154_clear_pending_addr and OTA frames.
  uint8_t mac_array[8];
  for (int i = 0; i < 8; ++i) {
    mac_array[i] = (mac >> (i * 8)) & 0xFF;
  }
  esp_ieee802154_clear_pending_addr(mac_array, false);
}

void Ieee802154::clearLastKnownSequenceNumberFor(uint64_t mac) {
  std::lock_guard<std::mutex> lock(_rx_mutex);
  _last_processed_sequence_number.erase(mac);
}

void Ieee802154::receive(OnMessage on_message) {
  std::lock_guard<std::mutex> lock(_rx_mutex);
  if (_initialized) {
    bool had_rx = (_on_message != nullptr || _on_data_request != nullptr);
    bool want_rx = (on_message != nullptr || _on_data_request != nullptr);
    if (want_rx && !had_rx) {
      ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(true));
      ESP_ERROR_CHECK(esp_ieee802154_receive());
    } else if (!want_rx && had_rx) {
      ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(false));
      ESP_ERROR_CHECK(esp_ieee802154_sleep());
    }
  }
  _on_message = on_message;
}

void Ieee802154::setChannel(uint8_t channel) {
  std::lock_guard<std::mutex> send_lock(_send_mutex);
  std::lock_guard<std::mutex> rx_lock(_rx_mutex);
  _configuration.channel = std::clamp(channel, (uint8_t)11, (uint8_t)26);
  if (_initialized) {
    ESP_ERROR_CHECK(esp_ieee802154_set_channel(_configuration.channel));
    // esp_ieee802154_set_channel() only updates the cached PIB state and sets a pending flag;
    // it does not write the new frequency to hardware until rx_init() or tx_init() runs.
    // If receiving is active, call esp_ieee802154_receive() so the channel switch is applied immediately.
    if (_on_message != nullptr || _on_data_request != nullptr || _on_promiscuous_frame != nullptr ||
        _configuration.promiscuous_mode || esp_ieee802154_get_state() == ESP_IEEE802154_RADIO_RECEIVE) {
      ESP_ERROR_CHECK(esp_ieee802154_receive());
    }
  }
}

void Ieee802154::setTxPower(int8_t tx_power) {
  std::lock_guard<std::mutex> send_lock(_send_mutex);
  _configuration.tx_power = tx_power;
  if (_initialized) {
    ESP_ERROR_CHECK(esp_ieee802154_set_txpower(_configuration.tx_power));
  }
}

int8_t Ieee802154::txPower() const {
  std::lock_guard<std::mutex> send_lock(_send_mutex);
  return _configuration.tx_power;
}

uint32_t Ieee802154::droppedFrames() const { return __ieee802154_dropped_frames.load(std::memory_order_relaxed); }

void Ieee802154::setPromiscuous(bool enable) {
  std::lock_guard<std::mutex> lock(_rx_mutex);
  _configuration.promiscuous_mode = enable;
  if (_initialized.load(std::memory_order_acquire)) {
    ESP_ERROR_CHECK(esp_ieee802154_set_promiscuous(enable));
    if (enable) {
      ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(true));
      ESP_ERROR_CHECK(esp_ieee802154_receive());
    }
  }
}

bool Ieee802154::isPromiscuous() const { return _configuration.promiscuous_mode; }

void Ieee802154::receivePromiscuous(OnPromiscuousFrame on_promiscuous_frame) {
  std::lock_guard<std::mutex> lock(_rx_mutex);
  _on_promiscuous_frame = on_promiscuous_frame;
  if (on_promiscuous_frame != nullptr) {
    _configuration.promiscuous_mode = true;
    if (_initialized.load(std::memory_order_acquire)) {
      ESP_ERROR_CHECK(esp_ieee802154_set_promiscuous(true));
      ESP_ERROR_CHECK(esp_ieee802154_set_rx_when_idle(true));
      ESP_ERROR_CHECK(esp_ieee802154_receive());
    }
  }
}

bool Ieee802154::energyDetect(int8_t &power, uint32_t duration_symbols, uint32_t timeout_ms) {
  std::lock_guard<std::mutex> lock(_send_mutex);
  if (!_initialized.load(std::memory_order_acquire)) {
    return false;
  }
  if (__ieee802154_ed_queue != nullptr) {
    xQueueReset(__ieee802154_ed_queue);
  }
  esp_err_t err = esp_ieee802154_energy_detect(duration_symbols);
  if (err != ESP_OK) {
    ESP_LOGE(Ieee802154Log::TAG, "esp_ieee802154_energy_detect failed: %s", esp_err_to_name(err));
    return false;
  }
  int8_t detected = 0;
  if (__ieee802154_ed_queue != nullptr &&
      xQueueReceive(__ieee802154_ed_queue, &detected, pdMS_TO_TICKS(timeout_ms)) == pdPASS) {
    power = detected;
    return true;
  }
  return false;
}

int8_t Ieee802154::ccaThreshold() const { return esp_ieee802154_get_cca_threshold(); }

uint8_t Ieee802154::nextSequenceNumber() const {
  std::lock_guard<std::mutex> lock(_send_mutex);
  return _sequence_number;
}

uint64_t Ieee802154::deviceMacAddress() const { return _device_mac; }

// Converts an 8-byte array in canonical big-endian order (e.g. from esp_read_mac)
// into a canonical 64-bit integer MAC address (mac_addr[0] is MSB).
uint64_t Ieee802154::macToMac(const uint8_t *mac_addr) {
  return ((uint64_t)mac_addr[0] << 56) + ((uint64_t)mac_addr[1] << 48) + ((uint64_t)mac_addr[2] << 40) +
         ((uint64_t)mac_addr[3] << 32) + ((uint64_t)mac_addr[4] << 24) + ((uint64_t)mac_addr[5] << 16) +
         ((uint64_t)mac_addr[6] << 8) + ((uint64_t)mac_addr[7]);
}

// Converts an 8-byte array in little-endian wire order (e.g. from 802.15.4 packet OTA)
// into a canonical 64-bit integer MAC address (mac_addr[7] is MSB, mac_addr[0] is LSB).
uint64_t Ieee802154::macToMacLE(const uint8_t *mac_addr) {
  return ((uint64_t)mac_addr[7] << 56) + ((uint64_t)mac_addr[6] << 48) + ((uint64_t)mac_addr[5] << 40) +
         ((uint64_t)mac_addr[4] << 32) + ((uint64_t)mac_addr[3] << 24) + ((uint64_t)mac_addr[2] << 16) +
         ((uint64_t)mac_addr[1] << 8) + ((uint64_t)mac_addr[0]);
}

// 8 bytes mac addresses array into short 16-bit address.
uint16_t Ieee802154::macToShort(const uint8_t *mac_addr) {
  return ((uint16_t)mac_addr[1] << 8) + ((uint16_t)mac_addr[0]);
}

bool IRAM_ATTR Ieee802154::parseFrame(const uint8_t *raw_frame, ReceivedFrame *received_frame) {
  if (raw_frame == nullptr || received_frame == nullptr) {
    return false;
  }

  auto length = raw_frame[0];
  received_frame->frame_length = length;
  received_frame->data_length = 0;

  // Minimum 802.15.4 frame has FCF (2), sequence number (1), and FCS (2) = 5 bytes
  if (length < 5) {
    return false;
  }

  auto *fcf = reinterpret_cast<const Ieee802154Specification::FrameControlField *>(raw_frame + 1);
  received_frame->fcf = *fcf;

  uint8_t mac_hdr_length = 3;              // FCF (2) + Sequence Number (1)
  const uint8_t *addr_ptr = raw_frame + 3; // points to sequence number byte

  received_frame->sequence_number = *addr_ptr++;

  if (fcf->dest_addr_mode == 0x2) {
    if (mac_hdr_length + 4 + 2 > length) {
      return false;
    }
    memcpy(&received_frame->dst_pan, addr_ptr, 2);
    addr_ptr += 2;
    memcpy(received_frame->dst_addr, addr_ptr, 2);
    addr_ptr += 2;
    mac_hdr_length += 4;
  } else if (fcf->dest_addr_mode == 0x3) {
    if (mac_hdr_length + 10 + 2 > length) {
      return false;
    }
    memcpy(&received_frame->dst_pan, addr_ptr, 2);
    addr_ptr += 2;
    memcpy(received_frame->dst_addr, addr_ptr, 8);
    addr_ptr += 8;
    mac_hdr_length += 10;
  } else if (fcf->dest_addr_mode != 0) {
    return false;
  }

  // Source PAN ID is only present if source address is present AND
  // (pan_id_compression is 0 when dest address is present, or dest address is absent).
  bool has_src_pan = false;
  if (fcf->src_addr_mode != 0) {
    if (fcf->dest_addr_mode != 0) {
      has_src_pan = !fcf->pan_id_compression;
    } else {
      has_src_pan = true;
    }
  }

  if (has_src_pan) {
    if (mac_hdr_length + 2 + 2 > length) {
      return false;
    }
    received_frame->with_src_pan = true;
    memcpy(&received_frame->src_pan, addr_ptr, 2);
    addr_ptr += 2;
    mac_hdr_length += 2;
  } else {
    received_frame->with_src_pan = false;
    if (fcf->pan_id_compression && fcf->dest_addr_mode != 0) {
      received_frame->src_pan = received_frame->dst_pan;
    }
  }

  if (fcf->src_addr_mode == 0x2) {
    if (mac_hdr_length + 2 + 2 > length) {
      return false;
    }
    memcpy(received_frame->src_addr, addr_ptr, 2);
    addr_ptr += 2;
    mac_hdr_length += 2;
  } else if (fcf->src_addr_mode == 0x3) {
    if (mac_hdr_length + 8 + 2 > length) {
      return false;
    }
    memcpy(received_frame->src_addr, addr_ptr, 8);
    addr_ptr += 8;
    mac_hdr_length += 8;
  } else if (fcf->src_addr_mode != 0) {
    return false;
  }

  // Calculate payload length (excluding MHR and 2-byte FCS)
  if (length >= mac_hdr_length + 2) {
    uint8_t payload_length = length - mac_hdr_length - 2;
    if (payload_length > sizeof(received_frame->data)) {
      payload_length = sizeof(received_frame->data);
    }
    if (payload_length > 0) {
      memcpy(received_frame->data, addr_ptr, payload_length);
    }
    received_frame->data_length = payload_length;
  } else {
    return false;
  }

  return true;
}

void Ieee802154::printFrameInfo(esp_ieee802154_frame_info_t &frame_info) {
  ESP_LOGI(Ieee802154Log::TAG, "-- Frame Info --");
  ESP_LOGI(Ieee802154Log::TAG, "  - Pending: %s", frame_info.pending ? "true" : "false");
  ESP_LOGI(Ieee802154Log::TAG, "  - Process: %s", frame_info.process ? "true" : "false");
  ESP_LOGI(Ieee802154Log::TAG, "  - Channel: %u", frame_info.channel);
  ESP_LOGI(Ieee802154Log::TAG, "  - RSSI: %d", frame_info.rssi);
  ESP_LOGI(Ieee802154Log::TAG, "  - LQI: %u", frame_info.lqi);
  ESP_LOGI(Ieee802154Log::TAG, "  - Timestamp: %llu", frame_info.timestamp);
}

void Ieee802154::printFrameControlField(const Ieee802154Specification::FrameControlField &fcf) {
  ESP_LOGI(Ieee802154Log::TAG, "-- Frame Control Field --");
  ESP_LOGI(Ieee802154Log::TAG, "  - Frame Type: %u", fcf.frame_type);
  ESP_LOGI(Ieee802154Log::TAG, "  - Security Enabled: %s", fcf.security_enabled ? "true" : "false");
  ESP_LOGI(Ieee802154Log::TAG, "  - Frame Pending: %s", fcf.frame_pending ? "true" : "false");
  ESP_LOGI(Ieee802154Log::TAG, "  - ACK Request: %s", fcf.ack_request ? "true" : "false");
  ESP_LOGI(Ieee802154Log::TAG, "  - PAN ID Compression: %s", fcf.pan_id_compression ? "true" : "false");
  ESP_LOGI(Ieee802154Log::TAG, "  - Destination Address Mode: %u", fcf.dest_addr_mode);
  ESP_LOGI(Ieee802154Log::TAG, "  - Frame Version: %u", fcf.frame_version);
  ESP_LOGI(Ieee802154Log::TAG, "  - Source Address Mode: %u", fcf.src_addr_mode);
}

void Ieee802154::printMessageAddresses(const ReceivedFrame &message) {
  // Print Destination Address
  if (message.fcf.dest_addr_mode == 0x2) { // 16-bit address
    ESP_LOGI(Ieee802154Log::TAG, "  - Destination Address: %02X%02X, PAN: 0x%04X", message.dst_addr[0],
             message.dst_addr[1], message.dst_pan);
  } else if (message.fcf.dest_addr_mode == 0x3) { // 64-bit address
    ESP_LOGI(Ieee802154Log::TAG, "  - Destination Address: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X, PAN: 0x%04X",
             message.dst_addr[0], message.dst_addr[1], message.dst_addr[2], message.dst_addr[3], message.dst_addr[4],
             message.dst_addr[5], message.dst_addr[6], message.dst_addr[7], message.dst_pan);
  }

  // Print Source Address
  if (message.fcf.src_addr_mode == 0x2) { // 16-bit address
    ESP_LOGI(Ieee802154Log::TAG, "  - Source Address: %02X%02X", message.src_addr[0], message.src_addr[1]);
  } else if (message.fcf.src_addr_mode == 0x3) { // 64-bit address
    ESP_LOGI(Ieee802154Log::TAG, "  - Source Address: %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X", message.src_addr[0],
             message.src_addr[1], message.src_addr[2], message.src_addr[3], message.src_addr[4], message.src_addr[5],
             message.src_addr[6], message.src_addr[7]);
  }
  if (message.with_src_pan) {
    ESP_LOGI(Ieee802154Log::TAG, "  - source PAN: 0x%04X", message.src_pan);
  } else {
    ESP_LOGI(Ieee802154Log::TAG, "  - No source PAN");
  }
}

void Ieee802154::printFrame(const ReceivedFrame &frame) {
  ESP_LOGI(Ieee802154Log::TAG, "-- Frame --");
  ESP_LOGI(Ieee802154Log::TAG, "  - frame length: %u", frame.frame_length);
  ESP_LOGI(Ieee802154Log::TAG, "  - payload length: %u", frame.data_length);
  ESP_LOGI(Ieee802154Log::TAG, "  - sequence number: %u", frame.sequence_number);
  printFrameControlField(frame.fcf);
  ESP_LOGI(Ieee802154Log::TAG, "-- Addresses & PAN --");
  printMessageAddresses(frame);
}
