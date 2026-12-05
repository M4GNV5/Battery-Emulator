#ifndef __HW_SBIDI_H__
#define __HW_SBIDI_H__

#include "hal.h"

class SbidiHal : public Esp32Hal {
 public:
  const char* name() { return "sBidi"; }

  // ESP32-C6 is single-core; pin all tasks to core 0.
  virtual int CORE_FUNCTION_CORE() override { return 0; }
  virtual int MODBUS_CORE() override { return 0; }
  virtual int WIFICORE() override { return 0; }

  // Not needed, GPIO 16 has hardware pullup for PSRAM compatibility
  virtual gpio_num_t PIN_5V_EN() { return GPIO_NUM_NC; }

  // Not needed, GPIO 17 is used as SCK input of MCP2517
  virtual gpio_num_t RS485_EN_PIN() { return GPIO_NUM_NC; }
  virtual gpio_num_t RS485_TX_PIN() { return GPIO_NUM_1; }
  virtual gpio_num_t RS485_RX_PIN() { return GPIO_NUM_0; }
  // Not needed, GPIO 19 is available as extra GPIO via pin header
  virtual gpio_num_t RS485_SE_PIN() { return GPIO_NUM_NC; }

  virtual gpio_num_t CAN_TX_PIN() { return GPIO_NUM_3; }
  virtual gpio_num_t CAN_RX_PIN() { return GPIO_NUM_2; }

  // Second native CAN port (ESP32-C6 TWAI1)
  virtual gpio_num_t CAN1_TX_PIN() { return GPIO_NUM_23; }
  virtual gpio_num_t CAN1_RX_PIN() { return GPIO_NUM_22; }

  // CCS support pins
  virtual gpio_num_t CCS_CP_RELAY_PIN() { return GPIO_NUM_21; }
  virtual gpio_num_t CCS_PP_RELAY_PIN() { return GPIO_NUM_6; }
  virtual gpio_num_t CCS_I2C_SDA_PIN() { return GPIO_NUM_11; }
  virtual gpio_num_t CCS_I2C_SCL_PIN() { return GPIO_NUM_10; }

  // Contactor handling
  virtual gpio_num_t NEGATIVE_CONTACTOR_PIN() { return GPIO_NUM_NC; }
  virtual gpio_num_t POSITIVE_CONTACTOR_PIN() { return GPIO_NUM_19; }
  virtual gpio_num_t PRECHARGE_PIN() { return GPIO_NUM_20; }

  // Automatic precharging
  virtual gpio_num_t HIA4V1_PIN() { return GPIO_NUM_NC; }
  virtual gpio_num_t INVERTER_DISCONNECT_CONTACTOR_PIN() { return GPIO_NUM_NC; }

  // SMA CAN contactor pins
  virtual gpio_num_t INVERTER_CONTACTOR_ENABLE_PIN() { return GPIO_NUM_NC; }

  // LED
  virtual gpio_num_t LED_PIN() { return GPIO_NUM_NC; }
  virtual uint8_t LED_MAX_BRIGHTNESS() { return 40; }

  virtual gpio_num_t BMS_POWER() { return GPIO_NUM_NC; }

  std::vector<comm_interface> available_interfaces() { return {comm_interface::CanNative, comm_interface::CanNative1}; }

  virtual const char* name_for_comm_interface(comm_interface comm) {
    switch (comm) {
      case comm_interface::CanNative:
        return "Internal CAN";
      case comm_interface::CanNative1:
        return "Inverter CAN";
    }
    return Esp32Hal::name_for_comm_interface(comm);
  }
};

#endif  // __HW_STARK_H__
