/**
 * @file   PwmOutput.cpp
 */
#include "PwmOutput.hpp"

bool PwmOutput::begin(uint8_t pin, uint32_t frequencyHz, uint16_t minUs, uint16_t maxUs, uint16_t initialUs)
{
  m_pin = pin;
  m_periodUs = 1000000UL / frequencyHz;
  m_minUs = minUs;
  m_maxUs = min<uint32_t>(maxUs, m_periodUs - 50);  // keep a low gap so the receiver sees a pulse
#if CONFIG_IDF_TARGET_ESP32
  m_attached = attachMcpwm(frequencyHz, constrain(initialUs, m_minUs, m_maxUs));
#else
  m_attached = ledcAttach(pin, frequencyHz, RESOLUTION_BITS);
#endif
  if (m_attached)
  {
    writeUs(initialUs);
  }
  return m_attached;
}

void PwmOutput::writeUs(uint16_t pulseUs)
{
  const uint16_t us = constrain(pulseUs, m_minUs, m_maxUs);
  m_lastUs = us;
  if (!m_attached)
  {
    return;
  }
#if CONFIG_IDF_TARGET_ESP32
  mcpwm_comparator_set_compare_value(m_comparator, us);  // 1 tick = 1 us, applied at the next pulse start
#else
  ledcWrite(m_pin, (static_cast<uint32_t>(us) << RESOLUTION_BITS) / m_periodUs);
#endif
}

#if CONFIG_IDF_TARGET_ESP32
namespace
{
// One MCPWM timer + operator per output frequency; each operator drives two outputs (generators A and B).
struct McpwmSlot
{
  uint32_t            frequencyHz;
  int                 group;
  mcpwm_timer_handle_t timer;
  mcpwm_oper_handle_t operatorHandle;
  uint8_t             used;  // outputs on this operator (max 2)
};
constexpr uint8_t MAX_SLOTS = 6;  // 2 groups x 3 timers/operators
McpwmSlot         s_slots[MAX_SLOTS] = {};
uint8_t           s_slotCount = 0;
uint8_t           s_timersInGroup[2] = {0, 0};

McpwmSlot* slotFor(uint32_t frequencyHz)
{
  for (uint8_t i = 0; i < s_slotCount; i++)
  {
    if ((s_slots[i].frequencyHz == frequencyHz) && (s_slots[i].used < 2))
    {
      return &s_slots[i];
    }
  }
  if (s_slotCount >= MAX_SLOTS)
  {
    return nullptr;
  }
  const int group = (s_timersInGroup[0] < 3) ? 0 : 1;
  if (s_timersInGroup[group] >= 3)
  {
    return nullptr;
  }

  mcpwm_timer_config_t timerConfig = {};
  timerConfig.group_id = group;
  timerConfig.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  timerConfig.resolution_hz = 1000000;  // 1 tick = 1 us
  timerConfig.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  timerConfig.period_ticks = 1000000UL / frequencyHz;
  mcpwm_timer_handle_t timer = nullptr;
  if (mcpwm_new_timer(&timerConfig, &timer) != ESP_OK)
  {
    return nullptr;
  }
  mcpwm_operator_config_t operatorConfig = {};
  operatorConfig.group_id = group;
  mcpwm_oper_handle_t operatorHandle = nullptr;
  if ((mcpwm_new_operator(&operatorConfig, &operatorHandle) != ESP_OK)
      || (mcpwm_operator_connect_timer(operatorHandle, timer) != ESP_OK)
      || (mcpwm_timer_enable(timer) != ESP_OK)
      || (mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP) != ESP_OK))
  {
    return nullptr;
  }
  s_timersInGroup[group]++;
  s_slots[s_slotCount] = {frequencyHz, group, timer, operatorHandle, 0};
  return &s_slots[s_slotCount++];
}
}  // namespace

bool PwmOutput::attachMcpwm(uint32_t frequencyHz, uint16_t initialUs)
{
  McpwmSlot* slot = slotFor(frequencyHz);
  if (slot == nullptr)
  {
    return false;
  }

  mcpwm_comparator_config_t comparatorConfig = {};
  comparatorConfig.flags.update_cmp_on_tez = true;  // a new width starts with the next pulse, never mid-pulse
  if (mcpwm_new_comparator(slot->operatorHandle, &comparatorConfig, &m_comparator) != ESP_OK)
  {
    return false;
  }
  mcpwm_comparator_set_compare_value(m_comparator, initialUs);

  mcpwm_generator_config_t generatorConfig = {};
  generatorConfig.gen_gpio_num = m_pin;
  mcpwm_gen_handle_t generator = nullptr;
  if ((mcpwm_new_generator(slot->operatorHandle, &generatorConfig, &generator) != ESP_OK)
      || (mcpwm_generator_set_action_on_timer_event(
              generator, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                                      MCPWM_GEN_ACTION_HIGH)) != ESP_OK)
      || (mcpwm_generator_set_action_on_compare_event(
              generator, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, m_comparator,
                                                        MCPWM_GEN_ACTION_LOW)) != ESP_OK))
  {
    return false;
  }
  slot->used++;
  return true;
}
#endif
