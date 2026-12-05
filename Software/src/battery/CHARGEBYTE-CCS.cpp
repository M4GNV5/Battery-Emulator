#include <cstdint>
#ifndef SMALL_FLASH_DEVICE

#include "../datalayer/datalayer.h"
#include "../shunt/Shunt.h"
#include "CHARGEBYTE-CCS.h"

/* Do not change code below unless you are sure what you are doing */
// will store last time a 1s CAN Message was sent

void ChargebyteCCSBattery::setupPrechargeI2C() {
  if (esp32hal->CCS_I2C_SDA_PIN() == GPIO_NUM_NC || esp32hal->CCS_I2C_SCL_PIN() == GPIO_NUM_NC) {
    logging.println("[CME-CCS] no precharge I2C pins on this board, precharge disabled");
    return;
  }

  i2c_master_bus_config_t bus_config = {
      .i2c_port = -1,
      .sda_io_num = esp32hal->CCS_I2C_SDA_PIN(),
      .scl_io_num = esp32hal->CCS_I2C_SCL_PIN(),
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .intr_priority = 0,
      .trans_queue_depth = 0,
      .flags = {.enable_internal_pullup = true, .allow_pd = false},
  };
  if (i2c_new_master_bus(&bus_config, &prechargeI2CBus) != ESP_OK) {
    logging.println("[CME-CCS] Failed initializing I2C bus");
    return;
  }

  i2c_device_config_t dev_config = {
      .dev_addr_length = I2C_ADDR_BIT_LEN_7,
      .device_address = PRECHARGE_DAC_ADDRESS,
      .scl_speed_hz = 100000,
      .scl_wait_us = 0,
      .flags = {},
  };
  if (i2c_master_bus_add_device(prechargeI2CBus, &dev_config, &prechargeDacDev) == ESP_OK) {
    logging.println("[CME-CCS] successfully initialized I2C DAC");
  } else {
    logging.println("[CME-CCS] Failed initializing I2C DAC");
  }
  setPrechargeVoltage(0, true);  // set 0V output and store in EEPROM

  dev_config.device_address = PRECHARGE_ADC_ADDRESS;
  uint8_t adcConfig = HV_ADC_CONFIG;
  if (i2c_master_bus_add_device(prechargeI2CBus, &dev_config, &hvAdcDev) == ESP_OK &&
      i2c_master_transmit(hvAdcDev, &adcConfig, 1, 100 / portTICK_PERIOD_MS) == ESP_OK) {
    logging.println("[CME-CCS] successfully initialized I2C ADC");
  } else {
    logging.println("[CME-CCS] Failed initializing I2C ADC, precharge disabled");
    if (hvAdcDev) {
      i2c_master_bus_rm_device(hvAdcDev);
      hvAdcDev = nullptr;
    }
  }
}

void ChargebyteCCSBattery::setPrechargeVoltage(uint16_t value, bool writeEEPROM) {
  if (!prechargeDacDev)
    return;

  uint8_t packet[3];
  packet[0] = writeEEPROM ? 0x60 : 0x40;
  packet[1] = value >> 4;
  packet[2] = (value & 0x0F) << 4;

  i2c_master_transmit(prechargeDacDev, packet, 3, 100 / portTICK_PERIOD_MS);
}

// reads the latest conversion result of the MCP3421 (12/14-bit mode: two data bytes, sign extended,
// followed by the config byte whose RDY bit is cleared when the result is new)
void ChargebyteCCSBattery::updateHvMeasurement() {
  static int ticksSinceSample = HV_ADC_STALE_TICKS;

  uint8_t data[3];
  hvSampleFresh =
      hvAdcDev && i2c_master_receive(hvAdcDev, data, 3, 10 / portTICK_PERIOD_MS) == ESP_OK && (data[2] & 0x80) == 0;
  if (hvSampleFresh) {
    ticksSinceSample = 0;
    int32_t raw = max((int16_t)0, (int16_t)(((uint16_t)data[0] << 8) | data[1]));
    // V_hv = raw * LSB * (top + bottom) / bottom, scaled from uV to dV
    measured_voltage_dV = (uint32_t)((int64_t)raw * HV_ADC_LSB_UV * (HV_DIVIDER_TOP_OHM + HV_DIVIDER_BOTTOM_OHM) /
                                     ((int64_t)HV_DIVIDER_BOTTOM_OHM * 100000));
  } else if (ticksSinceSample < HV_ADC_STALE_TICKS) {
    ticksSinceSample++;
  }

  hvMeasurementValid = ticksSinceSample < HV_ADC_STALE_TICKS;
  if (!hvMeasurementValid)
    measured_voltage_dV = 0;
}

void ChargebyteCCSBattery::dump_data() {
  logging.print("[CME-CCS] [Status] ");
  logging.print("hasChargebyteError = ");
  logging.print(hasChargebyteError);
  logging.print(", hasLowLevelError = ");
  logging.print(hasLowLevelError);
  logging.print(", inPrecharge = ");
  logging.print(inPrecharge);
  logging.print(", inCharge = ");
  logging.print(inCharge);
  logging.println();

  logging.print("[CME-CCS] [Values] ");
  logging.print("measured_voltage_dV = ");
  logging.print(measured_voltage_dV);
  logging.print(hvMeasurementValid ? "" : " (invalid)");
  logging.print(", precharge_dV = ");
  logging.print(precharge_dV);
  logging.print(", targetVoltage_dV = ");
  logging.print(targetVoltage_dV);
  logging.print(", targetCurrent_dA = ");
  logging.print(targetCurrent_dA);
  logging.print(", maxVoltage_dV = ");
  logging.print(maxVoltage_dV);
  logging.print(", maxCurrent_dA = ");
  logging.print(maxCurrent_dA);
  logging.print(", maxPower_W = ");
  logging.print(maxPower_W);
  logging.print(", SOC = ");
  logging.print(soc);
  logging.print(", energyCapacity_Wh = ");
  logging.print(energyCapacity_Wh);
  logging.println();
}

void ChargebyteCCSBattery::handle_precharge() {
  updateHvMeasurement();

  // step the DAC towards the requested precharge voltage once per fresh ADC sample.
  // without a valid measurement the output is kept off.
  static uint16_t prechargePos = 0;
  if (inPrecharge && hvMeasurementValid) {
    if (hvSampleFresh) {
      int32_t distance = (int32_t)precharge_dV - (int32_t)measured_voltage_dV;
      if (distance > 1000 && prechargePos < 4095 - 16)  // > 100V below
        prechargePos += 16;
      else if (distance > 100 && prechargePos < 4095 - 4)  // > 10V below
        prechargePos += 4;
      else if (distance > 0 && prechargePos < 4095)
        prechargePos += 1;
      else if (distance < -100 && prechargePos >= 4)  // > 10V above
        prechargePos -= 4;
      else if (distance < 0 && prechargePos > 0)
        prechargePos -= 1;

      setPrechargeVoltage(prechargePos);
    }
  } else if (prechargePos != 0) {
    prechargePos = 0;
    setPrechargeVoltage(0);
  }

  static uint16_t contactorCloseDelay = 0;
  if (inCharge) {
    if (contactorCloseDelay == 100)  // start precharging after 1s
      digitalWrite(esp32hal->PRECHARGE_PIN(), HIGH);
    else if (contactorCloseDelay == 1000)  // fully connect after 10s
      digitalWrite(esp32hal->POSITIVE_CONTACTOR_PIN(), HIGH);
    else if (contactorCloseDelay == 1200)  // turn off precharge contactor to reduce coil consumption
      digitalWrite(esp32hal->PRECHARGE_PIN(), LOW);

    if (contactorCloseDelay <= 1200)
      contactorCloseDelay++;
  } else {
    if (contactorCloseDelay == 1) {
      digitalWrite(esp32hal->PRECHARGE_PIN(), LOW);
      digitalWrite(esp32hal->POSITIVE_CONTACTOR_PIN(), LOW);
    }

    if (contactorCloseDelay > 300)
      contactorCloseDelay = 300;
    else if (contactorCloseDelay > 0)
      contactorCloseDelay--;
  }

  static bool wasInCharge = false;
  static uint16_t cpPpDisconnectDelay = 0;
  if (inCharge) {
    wasInCharge = true;
    cpPpDisconnectDelay = 0;
  } else if (wasInCharge && cpPpDisconnectDelay <= 6200) {
    if (emulator_pause_status == PAUSING || emulator_pause_status == PAUSED) {
      wasInCharge = false;
    } else if (cpPpDisconnectDelay == 0) {
      logging.println("Detected charge abort, waiting for 60 seconds...");
      cpPpDisconnectDelay++;
    } else if (cpPpDisconnectDelay == 6000) {  // disconnect CP and PP after 60s
      logging.println("Detected charge abort, disconnecting CP and PP...");
      digitalWrite(esp32hal->CCS_CP_RELAY_PIN(), LOW);
      digitalWrite(esp32hal->CCS_PP_RELAY_PIN(), LOW);
      cpPpDisconnectDelay++;
    } else if (cpPpDisconnectDelay >= 6199) {  // reconnect after 1.9 more seconds
      logging.println("Recovering from charge abort, reconnecting CP and PP...");
      digitalWrite(esp32hal->CCS_CP_RELAY_PIN(), HIGH);
      digitalWrite(esp32hal->CCS_PP_RELAY_PIN(), HIGH);
      wasInCharge = false;
      cpPpDisconnectDelay = 0;
    } else {
      cpPpDisconnectDelay++;
    }
  }
}

void ChargebyteCCSBattery::request_open_contactors() {
  if (digitalRead(esp32hal->PRECHARGE_PIN()) == HIGH) {
    logging.println("[CCS-CME] manual contactor open: precharge");
    digitalWrite(esp32hal->PRECHARGE_PIN(), LOW);
  } else if (digitalRead(esp32hal->POSITIVE_CONTACTOR_PIN()) == HIGH) {
    logging.println("[CCS-CME] manual contactor open: positive");
    digitalWrite(esp32hal->POSITIVE_CONTACTOR_PIN(), LOW);
  } else if (digitalRead(esp32hal->CCS_CP_RELAY_PIN()) == HIGH) {
    logging.println("[CCS-CME] manual contactor open: CP");
    digitalWrite(esp32hal->CCS_CP_RELAY_PIN(), LOW);
  }
}

void ChargebyteCCSBattery::request_close_contactors() {
  if (digitalRead(esp32hal->CCS_CP_RELAY_PIN()) == LOW) {
    logging.println("[CCS-CME] manual contactor close: CP");
    digitalWrite(esp32hal->CCS_CP_RELAY_PIN(), HIGH);
  } else if (digitalRead(esp32hal->PRECHARGE_PIN()) == LOW) {
    logging.println("[CCS-CME] manual contactor close: precharge");
    digitalWrite(esp32hal->PRECHARGE_PIN(), HIGH);
  } else if (digitalRead(esp32hal->POSITIVE_CONTACTOR_PIN()) == LOW) {
    logging.println("[CCS-CME] manual contactor close: posiive");
    digitalWrite(esp32hal->POSITIVE_CONTACTOR_PIN(), HIGH);
  }
}

void ChargebyteCCSBattery::update_values() {
  dump_data();

  static uint16_t presentVoltage_dV = 0;
  // report the real car side voltage when the HV ADC works. Without it fall back to
  // sending a fake precharge voltage, some cars accept this without real precharging.
  if (hvMeasurementValid)
    presentVoltage_dV = measured_voltage_dV;
  else if (inPrecharge && precharge_dV <= EVSE_MAX_VOLTAGE && precharge_dV > 0)
    presentVoltage_dV = precharge_dV;
  else if (inCharge && user_selected_shunt_type != ShuntType::None)
    presentVoltage_dV = datalayer.shunt.measured_voltage_dV;

  int32_t presentCurrent_dA = 0;
  if (inCharge && user_selected_shunt_type != ShuntType::None)
    presentCurrent_dA = datalayer.shunt.measured_amperage_mA / 100;

  CHARGEBYTE_302.data.u8[0] = (presentCurrent_dA + 32500) & 0xff;
  CHARGEBYTE_302.data.u8[1] = (presentCurrent_dA + 32500) >> 8;
  CHARGEBYTE_302.data.u8[2] = presentVoltage_dV & 0xff;
  CHARGEBYTE_302.data.u8[3] = presentVoltage_dV >> 8;

  if (emulator_pause_status == PAUSING || emulator_pause_status == PAUSED)
    CHARGEBYTE_302.data.u8[5] = 2;  // shutdown
  else
    CHARGEBYTE_302.data.u8[5] = 1;  // ready

  if (inPrecharge)
    datalayer.battery.status.real_bms_status = BMS_STANDBY;
  else if (inCharge)
    datalayer.battery.status.real_bms_status = BMS_ACTIVE;
  else if (hasLowLevelError || hasChargebyteError)
    datalayer.battery.status.real_bms_status = BMS_FAULT;
  else
    datalayer.battery.status.real_bms_status = BMS_DISCONNECTED;

  datalayer.battery.status.real_soc = soc;
  datalayer.battery.status.voltage_dV = presentVoltage_dV;
  datalayer.battery.status.current_dA = presentCurrent_dA;
  datalayer.battery.status.remaining_capacity_Wh = energyCapacity_Wh * soc / 10000;
  datalayer.battery.info.total_capacity_Wh = energyCapacity_Wh;
  datalayer.battery.info.max_design_voltage_dV = maxVoltage_dV;

  datalayer.battery.status.max_charge_power_W = maxPower_W;
  datalayer.battery.status.max_discharge_power_W = maxPower_W;
}

void ChargebyteCCSBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  bool isChargebyteFrame = true;
  switch (rx_frame.ID) {
    case 0x100:
      if ((rx_frame.data.u8[2] >> 4) >= 3)
        hasLowLevelError = true;
      else
        hasLowLevelError = false;

      inPrecharge = false;
      inCharge = false;
      if ((rx_frame.data.u8[1] & 0xf) == 5)
        inPrecharge = true;
      else if ((rx_frame.data.u8[1] & 0xf) == 6)
        inCharge = true;
      break;
    case 0x102:
      if (rx_frame.data.u8[1] == 0)
        hasChargebyteError = false;
      else
        hasChargebyteError = true;
      break;
    case 0x202:
      if (rx_frame.data.u8[0] * 50 < 10000)
        soc = rx_frame.data.u8[0] * 50;
      break;
    case 0x201:
      targetCurrent_dA = ((uint16_t)rx_frame.data.u8[1] << 8) | rx_frame.data.u8[0];
      targetVoltage_dV = ((uint16_t)rx_frame.data.u8[3] << 8) | rx_frame.data.u8[2];
      precharge_dV = ((uint16_t)rx_frame.data.u8[5] << 8) | rx_frame.data.u8[4];
      break;
    case 0x200:
      maxCurrent_dA = ((uint16_t)rx_frame.data.u8[1] << 8) | rx_frame.data.u8[0];
      maxPower_W = (((uint32_t)rx_frame.data.u8[3] << 8) | rx_frame.data.u8[2]) * 100;
      if (maxPower_W == UINT16_MAX * 100)
        maxPower_W = 10000;
      maxVoltage_dV = ((uint16_t)rx_frame.data.u8[5] << 8) | rx_frame.data.u8[4];
      break;
    case 0x203:
      energyCapacity_Wh = ((uint16_t)rx_frame.data.u8[1] << 8) | rx_frame.data.u8[0];
      if (energyCapacity_Wh == UINT16_MAX)
        energyCapacity_Wh = 50000;
      break;
    default:
      isChargebyteFrame = false;
      break;
  }

  if (isChargebyteFrame)
    datalayer.battery.status.CAN_battery_still_alive = CAN_STILL_ALIVE;
}

void ChargebyteCCSBattery::transmit_can(unsigned long now) {
  static unsigned long previousTransmit = 0;
  // Send 100ms CAN Message
  if (now - previousTransmit >= INTERVAL_100_MS) {
    previousTransmit = now;

    transmit_can_frame(&CHARGEBYTE_300);
    transmit_can_frame(&CHARGEBYTE_301);
    transmit_can_frame(&CHARGEBYTE_302);
    transmit_can_frame(&CHARGEBYTE_303);
    transmit_can_frame(&CHARGEBYTE_304);
    transmit_can_frame(&CHARGEBYTE_305);
    transmit_can_frame(&CHARGEBYTE_306);
    transmit_can_frame(&CHARGEBYTE_307);
  }
}

void ChargebyteCCSBattery::setup() {
  pinMode(esp32hal->PRECHARGE_PIN(), OUTPUT);
  pinMode(esp32hal->POSITIVE_CONTACTOR_PIN(), OUTPUT);
  pinMode(esp32hal->CCS_CP_RELAY_PIN(), OUTPUT);
  pinMode(esp32hal->CCS_PP_RELAY_PIN(), OUTPUT);
  digitalWrite(esp32hal->PRECHARGE_PIN(), LOW);
  digitalWrite(esp32hal->POSITIVE_CONTACTOR_PIN(), LOW);
  digitalWrite(esp32hal->CCS_CP_RELAY_PIN(), HIGH);
  digitalWrite(esp32hal->CCS_PP_RELAY_PIN(), HIGH);

  strncpy(datalayer.system.info.battery_protocol, "CCS using chargebyte CME/CCF", 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  datalayer.battery.status.voltage_dV = 3500;
  datalayer.battery.info.min_design_voltage_dV = 1000;
  datalayer.battery.info.max_design_voltage_dV = 5000;
  datalayer.battery.info.min_cell_voltage_mV = 3200;
  datalayer.battery.info.max_cell_voltage_mV = 4200;

  // fake data
  datalayer.battery.info.number_of_cells = 4;
  datalayer.battery.status.cell_voltages_mV[0] = 4000;
  datalayer.battery.status.cell_voltages_mV[1] = 4000;
  datalayer.battery.status.cell_voltages_mV[2] = 4000;
  datalayer.battery.status.cell_voltages_mV[3] = 4000;
  datalayer.battery.status.cell_min_voltage_mV = 4000;
  datalayer.battery.status.cell_max_voltage_mV = 4000;
  datalayer.battery.status.temperature_min_dC = 200;
  datalayer.battery.status.temperature_max_dC = 200;

  setupPrechargeI2C();
}

#endif
