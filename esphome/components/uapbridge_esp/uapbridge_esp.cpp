#include "uapbridge_esp.h"
#include "esphome/core/hal.h"
#include "esphome/components/uart/uart_component_esp_idf.h"

namespace esphome {
namespace uapbridge_esp {
static const char *const TAG = "uapbridge_esp";

void UAPBridge_esp::dump_config() {
  UAPBridge::dump_config();
  ESP_LOGCONFIG(TAG, "  Bus Timeout: %u ms", (unsigned) this->bus_timeout_ms);
  ESP_LOGCONFIG(TAG, "  V6: explicit commands only; scan delay %u ms", (unsigned) this->scan_reply_delay_ms_);
}

void UAPBridge_esp::loop() {
  this->loop_fast();
  this->loop_slow();
  this->check_bus_timeout();

  if (this->data_has_changed) {
    ESP_LOGD(TAG, "UAPBridge_esp::loop() - received Data has changed.");
    this->clear_data_changed_flag();
    this->state_callback_.call();
  }
}

/**
 * Detect loss of the bus: if no valid broadcast was received for bus_timeout_ms the door state
 * is no longer known. Only state reporting is reset, no command is sent or cleared.
 * Evaluation restarts automatically with the next valid broadcast (same as after boot).
 */
void UAPBridge_esp::check_bus_timeout() {
  bool is_timed_out = (millis() - this->last_broadcast_time) > this->bus_timeout_ms;

  // Only trigger the error if the connection WAS healthy, but has NOW timed out
  if (this->valid_broadcast && is_timed_out) {
    ESP_LOGW(TAG, "No valid broadcast received for %u ms - door state unknown", (unsigned) this->bus_timeout_ms);
    this->valid_broadcast = false;
    this->next_action = hoermann_action_none;
    this->state = hoermann_state_unkown;
    this->state_string = "unknown";
    this->data_has_changed = true;
  }
}

void UAPBridge_esp::loop_fast() {
  if (this->next_action != hoermann_action_none && millis() - this->command_queued_ms_ > 500) {
    this->next_action = hoermann_action_none;
    ESP_LOGW(TAG, "Command expired");
  }
  this->receive();

  if (millis() - this->last_call < CYCLE_TIME) {
    // avoid unnecessary frequent calls 
    return;
  }
  this->last_call = millis();
  if(this->send_time!=0 && (static_cast<int32_t>(millis() - this->send_time) >= 0)) {
    ESP_LOGVV(TAG, "loop: transmitting");
    const bool is_scan = this->tx_length == 5;
    const uint32_t start_us = micros();
    if (!is_scan && this->tx_length == 6 && (this->tx_data[3] != 0 || this->tx_data[4] != 0x10)) {
      if (!this->valid_broadcast || millis() - this->last_broadcast_time > 500 ||
          millis() - this->command_queued_ms_ > 500 ||
          ((this->broadcast_status & hoermann_state_error) &&
           !(this->tx_data[3] == 0xFF && this->tx_data[4] == 0x10))) {
        this->tx_data[3] = 0;
        this->tx_data[4] = 0x10;
        this->tx_data[5] = calc_crc8(this->tx_data, 5);
      }
    }
    this->transmit();
    const uint32_t end_us = micros();
    this->send_time = 0;
    if (this->is_failed()) return;
    if (!is_scan && this->tx_length == 6 && (this->tx_data[3] != 0 || this->tx_data[4] != 0x10)) {
      ESP_LOGI(TAG, "Command TX completed: 0x%02X%02X (not motor ACK)", this->tx_data[4], this->tx_data[3]);
    }
    // Log only AFTER transmit; timestamps are software markers, not RS485 edges.
    if (is_scan) {
      ESP_LOGD(TAG, "SCAN delay_cfg=%u ms parse_to_tx_call=%lu us tx_call_to_return=%lu us",
               (unsigned) this->scan_reply_delay_ms_,
               (unsigned long) (start_us - this->scan_parsed_us_),
               (unsigned long) (end_us - start_us));
    } else if (this->tx_length == 6 && !this->status_poll_logged_) {
      this->status_poll_logged_ = true;
      ESP_LOGI(TAG, "First CRC-valid STATUS POLL answered");
    }
  }
}
/**
 * this seems to be a function that only logs stati and makes errorcorrections
 */
void UAPBridge_esp::loop_slow() {
  if (millis() - this->last_call_slow < CYCLE_TIME_SLOW) {
    // avoid unnecessary frequent calls 
    return;
  }
  this->last_call_slow = millis();

    if (this->ignore_next_event) {
      this->ignore_next_event = false;
    } else if (!this->valid_broadcast) {
      // no valid broadcast received yet --> door state is still unknown, nothing to evaluate
      return;
    } else {
      ESP_LOGD(TAG, "loop_slow called - %02x %02x == %d", (uint8_t)(this->broadcast_status >> 8), (uint8_t)this->broadcast_status, this->broadcast_status);
      hoermann_state_t new_state = hoermann_state_stopped;

      if (this->broadcast_status & hoermann_state_open) {
        new_state = hoermann_state_open;
      } else if (this->broadcast_status & hoermann_state_closed) {
        new_state = hoermann_state_closed;
      } else if ((this->broadcast_status & (hoermann_state_direction | hoermann_state_moving)) == hoermann_state_opening) {
        new_state = hoermann_state_opening;
      } else if ((this->broadcast_status & (hoermann_state_direction | hoermann_state_moving)) == hoermann_state_closing) {
        new_state = hoermann_state_closing;
      } else if (this->broadcast_status & hoermann_state_venting) {
        new_state = hoermann_state_venting;
      }

      if (new_state != this->state) {
        this->handle_state_change(new_state);
      }

      this->update_boolean_state("relay", this->relay_enabled, (this->broadcast_status & hoermann_state_opt_relay));
      this->update_boolean_state("light", this->light_enabled, (this->broadcast_status & hoermann_state_light_relay));
      this->update_boolean_state("vent", this->venting_enabled, (this->broadcast_status & hoermann_state_venting));
      this->update_boolean_state("err", this->error_state, (this->broadcast_status & hoermann_state_error));
      this->update_boolean_state("prewarn", this->prewarn_state, (this->broadcast_status & hoermann_state_prewarn));

      // --- Auto Error Correction ---
      if(this->auto_correction) {
        // if error just came up
        if (((this->broadcast_status & hoermann_state_error) == hoermann_state_error)) {
          // if an error is detected and door is open/closed then try to reset it by requesting opening/closing without movement
          ESP_LOGD(TAG, "autocorrection started");
          if (new_state == hoermann_state_open) {
            this->set_command(true, hoermann_action_open);
          } else if (new_state == hoermann_state_closed) {
            this->set_command(true, hoermann_action_close);
          } else if (new_state == hoermann_state_stopped) {
            // in this state it is not possible to clear the error. But the next open or close cycle will clear it
          }
          this->auto_correction_in_progress = true;
        }
        // HINT: i guess if light is on it is sufficent to toggle the light off to reset the error
        // HINT: propably not. this will disable the lamp after correcting the error
        // or both
        if (this->auto_correction_in_progress && (this->broadcast_status & hoermann_state_light_relay)) {
          this->set_command(true, hoermann_action_toggle_light);
          this->auto_correction_in_progress = false;
        }
      }
      // --- Auto Error Correction ---
    }
}

void UAPBridge_esp::receive() {
  uint8_t   length  = 0;
  uint8_t   counter = 0;
  bool   newData = false;
  while (this->available() > 0) {
#if ESPHOME_LOGLEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
    if (this->byte_cnt > 5) {
    	// data have not been fetched and will be ignored --> log them at least for debugging purposes
    	char temp[4];
    	sprintf(temp, "%02X ", this->rx_data[0]);
    	ESP_LOGVV(TAG, "in receive while avaiable: %s", temp);
    }
#endif
    // shift old elements and read new; only the last 5 bytes are evaluated; if there are more in the buffer, the older ones are ignored
    for (uint8_t i = 0; i < 4; i++) {
      this->rx_data[i] = this->rx_data[i+1];
    }
    if(this->read_byte(&this->rx_data[4])){
      //if read was successful
      this->byte_cnt++;
    }
    newData = true;
  }
  if (newData) {
    ESP_LOGVV(TAG, "new data received");
    newData = false;
    // Slave scan
    // 28 82 01 80 06
    if (this->rx_data[0] == UAP1_ADDR) {
      length = this->rx_data[1] & 0x0F;
      if (this->rx_data[2] == CMD_SLAVE_SCAN && this->rx_data[3] == UAP1_ADDR_MASTER && length == 2 && calc_crc8(this->rx_data, length + 3) == 0x00) {
        ESP_LOGVV(TAG, "SlaveScan: %s", print_data(this->rx_data, 0, 5));
        ESP_LOGV(TAG, "->      SlaveScan"); 
        counter = (this->rx_data[1] & 0xF0) + 0x10;
        this->tx_data[0] = UAP1_ADDR_MASTER;
        this->tx_data[1] = 0x02 | counter;
        this->tx_data[2] = UAP1_TYPE;
        this->tx_data[3] = UAP1_ADDR;
        this->tx_data[4] = calc_crc8(this->tx_data, 4);
        this->tx_length = 5;
        // Only identification replies are delayed in V3; unchanged status scheduling.
        this->scan_parsed_us_ = micros();
        this->send_time = millis() + this->scan_reply_delay_ms_;
        if (this->send_time == 0) this->send_time = 1;
      }
    }
    // Broadcast status
    // 00 92 12 02 35
    if (this->rx_data[0] == BROADCAST_ADDR) {
      length = this->rx_data[1] & 0x0F;
      if (length == 2 && calc_crc8(this->rx_data, length + 3) == 0x00) {
        ESP_LOGVV(TAG, "Broadcast: %s", print_data(this->rx_data, 0, 5));
        ESP_LOGV(TAG, "->      Broadcast");
        this->broadcast_status = this->rx_data[2];
        this->broadcast_status |= (uint16_t)this->rx_data[3] << 8;
        this->last_broadcast_time = millis();
        if (!this->valid_broadcast) {
          ESP_LOGI(TAG, "HCP status received");
          this->valid_broadcast = true;
          this->data_has_changed = true;
        }
      }
    }
    // Slave status request (only 4 byte --> other indices of rx_data!)
    // 28 A1 20 2E
    if (this->rx_data[1] == UAP1_ADDR) {
      length = this->rx_data[2] & 0x0F;
      if (this->rx_data[3] == CMD_SLAVE_STATUS_REQUEST && length == 1 && calc_crc8(&this->rx_data[1], length + 3) == 0x00) {
        ESP_LOGVV(TAG, "Slave status request: %s", print_data(this->rx_data, 1, 5));
        ESP_LOGV(TAG, "->      Slave status request");
        counter = (this->rx_data[2] & 0xF0) + 0x10;
        this->tx_data[0] = UAP1_ADDR_MASTER;
        this->tx_data[1] = 0x03 | counter;
        this->tx_data[2] = CMD_SLAVE_STATUS_RESPONSE;
        auto action = this->next_action;
        if (!this->valid_broadcast || millis() - this->last_broadcast_time > 500 ||
            millis() - this->command_queued_ms_ > 500 ||
            (action != hoermann_action_stop && (this->broadcast_status & hoermann_state_error))) {
          action = hoermann_action_none;
        }
        this->tx_data[3] = (uint8_t)(action & 0xFF);
        this->tx_data[4] = (uint8_t)((action >> 8) & 0xFF);
        this->next_action = hoermann_action_none;
        this->tx_data[5] = calc_crc8(this->tx_data, 5);
        this->tx_length = 6;
        this->send_time = millis();
      }
    }
#if ESPHOME_LOGLEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
    // just print the data
    if (this->byte_cnt >= 5) {
      ESP_LOGVV(TAG, "Just printed: %s", print_data(this->rx_data, 0, 5));
    }	
#endif
  }
}

void UAPBridge_esp::transmit() {
  // V4: ESPHome >= 2026.10, ESP32 ESP-IDF hardware UART only.
  auto *idf_uart = static_cast<uart::IDFUARTComponent *>(this->parent_);
  const auto release_rts = [this]() {
    if (this->rts_pin_ != nullptr) this->rts_pin_->digital_write(false);
  };
  const auto restore_19200 = [this]() {
    this->parent_->set_baud_rate(19200);
    this->parent_->set_data_bits(8);
    this->parent_->set_parity(uart::UARTParityOptions::UART_CONFIG_PARITY_NONE);
    this->parent_->set_stop_bits(1);
  };
  const auto abort_tx = [this, &release_rts, &restore_19200](const char *stage, int code) {
    release_rts();
    ESP_LOGE(TAG, "TX aborted at %s (code=%d); restoring UART and stopping bridge", stage, code);
    // Fallback only on failure; never send a payload with invalid framing.
    restore_19200();
    this->parent_->load_settings(false);
    this->mark_failed();
  };
  const auto flush_ok = uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS;

  if (this->rts_pin_ != nullptr) this->rts_pin_->digital_write(true);
  const uint32_t t0 = micros();
  // Same emulated sync break as V3: 0x00 at 9600 7N1.
  this->parent_->set_baud_rate(9600);
  this->parent_->set_data_bits(7);
  this->parent_->set_parity(uart::UARTParityOptions::UART_CONFIG_PARITY_NONE);
  this->parent_->set_stop_bits(1);
  const auto break_config = idf_uart->apply_settings_live();
  if (break_config != ESP_OK) {
    abort_tx("configure break", (int) break_config);
    return;
  }
  const uint32_t t1 = micros();
  this->write_byte(0x00);
  const auto break_flush = this->flush();
  if (break_flush != flush_ok) {
    abort_tx("flush break", (int) break_flush);
    return;
  }
  const uint32_t t2 = micros();

  restore_19200();
  const auto data_config = idf_uart->apply_settings_live();
  if (data_config != ESP_OK) {
    abort_tx("configure data", (int) data_config);
    return;
  }
  const uint32_t t3 = micros();
  this->write_array(this->tx_data, this->tx_length);
  const auto data_flush = this->flush();
  if (data_flush != flush_ok) {
    abort_tx("flush data", (int) data_flush);
    return;
  }
  const uint32_t t4 = micros();
  release_rts();

  // Software timings only; no log during the actual UART sequence.
  if (this->tx_length == 5) {
    ESP_LOGD(TAG, "LIVE_TX setup_break=%lu us break_write_flush=%lu us setup_data=%lu us data_write_flush=%lu us",
             (unsigned long) (t1 - t0), (unsigned long) (t2 - t1),
             (unsigned long) (t3 - t2), (unsigned long) (t4 - t3));
  }
}

/**
 * Helper to set next Command and *not* skip Current Command before end was sent
 */
void UAPBridge_esp::set_command(bool cond, const hoermann_action_t command) {
  if (!cond) return;
  if (command != hoermann_action_open && command != hoermann_action_close && command != hoermann_action_stop && command != hoermann_action_impulse &&
      command != hoermann_action_toggle_light && command != hoermann_action_venting) return;
  if (this->auto_correction || this->is_failed() || !this->valid_broadcast ||
      millis() - this->last_broadcast_time > 500 || this->state == hoermann_state_unkown ||
      (command != hoermann_action_stop && (this->broadcast_status & hoermann_state_error))) {
    ESP_LOGW(TAG, "Command rejected: bridge not ready or error");
    return;
  }
  if (this->next_action != hoermann_action_none && millis() - this->command_queued_ms_ <= 500 && command != hoermann_action_stop) {
    ESP_LOGW(TAG, "Command rejected: pending request");
    return;
  }
  this->next_action = command;
  this->command_queued_ms_ = millis();
  ESP_LOGI(TAG, "Command queued: 0x%04X", (unsigned) command);
}

void UAPBridge_esp::action_open() {
  ESP_LOGD(TAG, "Action: open called");
  this->set_command((this->state == hoermann_state_closed || this->state == hoermann_state_stopped || this->state == hoermann_state_venting), hoermann_action_open);
}

void UAPBridge_esp::action_close() {
  ESP_LOGD(TAG, "Action: close called");
  this->set_command((this->state == hoermann_state_open || this->state == hoermann_state_stopped || this->state == hoermann_state_venting), hoermann_action_close);
}

void UAPBridge_esp::action_stop() {
  ESP_LOGD(TAG, "Action: stop called");
  this->set_command((this->state == hoermann_state_opening || this->state == hoermann_state_closing), hoermann_action_stop);
}

void UAPBridge_esp::action_venting() {
  ESP_LOGD(TAG, "Action: venting called");
  this->set_command(this->state == hoermann_state_closed || this->state == hoermann_state_open || this->state == hoermann_state_stopped, hoermann_action_venting);
}

void UAPBridge_esp::action_toggle_light() {
  ESP_LOGD(TAG, "Action: toggle light called");
  this->set_command(true, hoermann_action_toggle_light);
}

void UAPBridge_esp::action_impulse() {
  ESP_LOGD(TAG, "Action: impulse called");
  this->set_command(true, hoermann_action_impulse);
}

UAPBridge_esp::hoermann_state_t UAPBridge_esp::get_state() {
  return this->state;
}

std::string UAPBridge_esp::get_state_string() {
  return this->state_string;
}

void UAPBridge_esp::set_venting(bool state) {
  if (state) {
    this->action_venting();
  } else if (this->state == hoermann_state_venting) {
    this->action_close();
  }
  ESP_LOGD(TAG, "Venting state set to %s", state ? "ON" : "OFF");
}

void UAPBridge_esp::set_light(bool state) {
  this->set_command((((this->broadcast_status & hoermann_state_light_relay) != 0) != state), hoermann_action_toggle_light);
  ESP_LOGD(TAG, "Light state set to %s", state ? "ON" : "OFF");
}

uint8_t UAPBridge_esp::calc_crc8(uint8_t *p_data, uint8_t length) {
  uint8_t i;
  uint8_t data;
  uint8_t crc = 0xF3;
  
  for(i = 0; i < length; i++) {
    /* XOR-in next input byte */
    data = *p_data ^ crc;
    p_data++;
    /* get current CRC value = remainder */
    crc = crc_table[data];
  }
  
  return crc;
}

char* UAPBridge_esp::print_data(uint8_t *p_data, uint8_t from, uint8_t to) {
	char temp[4];
	static char output[30];

  sprintf(output, "%5lu: ", millis() & 0xFFFFul);
	for (uint8_t i = from; i < to; i++) {
		sprintf(temp, "%02X ", p_data[i]);
		strcat(output, temp);
	}
	this->byte_cnt = 0;
  return &output[0];
}

void UAPBridge_esp::handle_state_change(hoermann_state_t new_state) {
  this->state = new_state;
  ESP_LOGV(TAG, "State changed from %s to %d", this->state_string.c_str(), new_state);
  switch (new_state) {
    case hoermann_state_open:
      this->state_string = "Open";
      break;
    case hoermann_state_closed:
      this->state_string = "Closed";
      break;
    case hoermann_state_opening:
      this->state_string = "Opening";
      break;
    case hoermann_state_closing:
      this->state_string = "Closing";
      break;
    case hoermann_state_venting:
      this->state_string = "Venting";
      break;
    case hoermann_state_stopped:
      this->state_string = "Stopped";
      break;
    default:
      this->state_string = "Error";
      break;
  }

  this->data_has_changed = true;
}

void UAPBridge_esp::update_boolean_state(const char * name, bool &current_state, bool new_state) {
  ESP_LOGV(TAG, "update_boolean_state: %s from %s to %s", name, current_state ? "true" : "false", new_state ? "true" : "false");
  if (current_state != new_state) {
    current_state = new_state;
    this->data_has_changed = true;
  }
}

}  // namespace uapbridge_esp
}  // namespace esphome
