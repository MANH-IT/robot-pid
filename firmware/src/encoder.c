#include "encoder.h"

#include <math.h>

#include "robot_config.h"

/* Bảng chuyển state cũ -> state mới cho quadrature x4.
 * Index = (prev_state << 2) | state; giá trị 0 = chuyển không hợp lệ
 * (nhiễu hoặc hai kênh đổi cùng lúc) nên không cộng count. */
static const int8_t quadrature_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static Encoder *registry[MOTOR_COUNT];

/* Chốt cửa sổ 1000ms: gom quy tắc bad/good window ở một chỗ để nhánh bad-delta
 * và nhánh thường không lệch nhau. bad_window=1 => tăng bad_windows (bão hòa),
 * fault khi >=2; bad_window=0 => clear bad_windows/fault. */
static void close_signal_window(Encoder *enc, uint8_t bad_window)
{
    if (bad_window) {
        if (enc->bad_windows < 0xFFu) {
            enc->bad_windows++;
        }
        if (enc->bad_windows >= 2u) {
            enc->signal_fault = 1u;
        }
    } else {
        enc->bad_windows = 0u;
        enc->signal_fault = 0u;
    }
    enc->seen_levels = 0u;
    enc->transition_seen = 0u;
    enc->bad_sample_seen = 0u;
    enc->signal_window_ms = 0u;
}

static uint8_t read_state(const Encoder *enc)
{
    uint8_t a = (HAL_GPIO_ReadPin(enc->port_a, enc->pin_a) == GPIO_PIN_SET) ? 1u : 0u;
    uint8_t b = (HAL_GPIO_ReadPin(enc->port_b, enc->pin_b) == GPIO_PIN_SET) ? 1u : 0u;
    return (uint8_t)((a << 1) | b);
}

static void observe_levels(Encoder *enc)
{
    uint8_t a = (HAL_GPIO_ReadPin(enc->port_a, enc->pin_a) == GPIO_PIN_SET) ? 1u : 0u;
    uint8_t b = (HAL_GPIO_ReadPin(enc->port_b, enc->pin_b) == GPIO_PIN_SET) ? 1u : 0u;

    enc->seen_levels |= a ? 0x02u : 0x01u;
    enc->seen_levels |= b ? 0x08u : 0x04u;
}

static Encoder *get_encoder(MotorId id)
{
    if ((uint8_t)id >= MOTOR_COUNT) {
        return NULL;
    }
    return registry[id];
}

void encoder_init(Encoder *enc, MotorId id, TIM_HandleTypeDef *timer,
                  GPIO_TypeDef *port_a, uint16_t pin_a,
                  GPIO_TypeDef *port_b, uint16_t pin_b,
                  float cpr, uint8_t invert)
{
    if (enc == NULL || (uint8_t)id >= MOTOR_COUNT) {
        return;
    }

    enc->id = id;
    enc->timer = timer;
    enc->port_a = port_a;
    enc->pin_a = pin_a;
    enc->port_b = port_b;
    enc->pin_b = pin_b;
    enc->invert = invert;
    enc->cpr = cpr;
    enc->count = 0;
    enc->last_count = 0;
    enc->last_delta = 0;
    enc->rpm = 0.0f;
    enc->seen_levels = 0u;
    enc->transition_seen = 0u;
    enc->bad_sample_seen = 0u;
    enc->signal_fault = 0u;
    enc->bad_windows = 0u;
    enc->signal_window_ms = 0u;
    enc->prev_state = read_state(enc);

    registry[id] = enc;

    if (timer != NULL) {
        HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(timer, 0);
        enc->count = 0;
        enc->last_count = 0;
    }
}

/* ISR: chỉ đọc 2 chân, tra bảng và cộng bộ đếm. Không tính RPM,
 * không gọi HAL_ có blocking, không delay. */
void encoder_handle_edge(MotorId id)
{
    Encoder *enc = get_encoder(id);
    uint8_t state;
    uint8_t confirm1;
    uint8_t confirm2;
    uint8_t index;
    int8_t delta;

    if (enc == NULL || enc->timer != NULL) {
        return;
    }

    state = read_state(enc);
    if (state == enc->prev_state) {
        return; /* cạnh giả / ngắt trùng */
    }
    /* Đọc lại nhiều lần để loại xung nhiễu rất ngắn trên đường EXTI. */
    confirm1 = read_state(enc);
    confirm2 = read_state(enc);
    if (confirm1 != state || confirm2 != state) {
        return;
    }

    index = (uint8_t)((enc->prev_state << 2) | state);
    delta = quadrature_table[index & 0x0Fu];

    if (delta != 0) {
        enc->count = (int32_t)((uint32_t)enc->count + (uint32_t)delta);
        enc->prev_state = state;
        enc->transition_seen = 1u;
    }
    /* delta == 0: chuyển không hợp lệ (nhiễu/2 bit đổi cùng lúc) -> bỏ qua,
     * KHÔNG cập nhật prev_state để tránh biến nhiễu thành bước đếm giả. */
}

/* Một lần lấy mẫu cho cả 4 encoder trong cùng chu kỳ PID. */
void encoder_sample_all(float dt_sec)
{
    uint8_t id;
    uint32_t step_ms;

    for (id = 0u; id < MOTOR_COUNT; id++) {
        Encoder *enc = get_encoder((MotorId)id);
        int32_t current;
        int32_t delta;
        uint32_t primask;

        if (enc == NULL) {
            continue;
        }

        primask = __get_PRIMASK();
        __disable_irq();
        if (enc->timer != NULL) {
            current = (int32_t)__HAL_TIM_GET_COUNTER(enc->timer);
        } else {
            current = enc->count;
        }
        if (primask == 0u) {
            __enable_irq();
        }

        if (enc->timer != NULL) {
            delta = (int16_t)((uint16_t)current - (uint16_t)enc->last_count);
        } else {
            delta = current - enc->last_count;
        }

        if (enc->invert) {
            delta = -delta;
        }

        step_ms = (uint32_t)(dt_sec * 1000.0f + 0.5f);
        /* observe_levels() chỉ cập nhật khi mẫu delta được chấp nhận.
         * Mẫu delta phi vật lý có thể đi kèm trạng thái chân nhiễu/rác,
         * nên không đưa vào seen_levels để tránh làm sai chẩn đoán quadrature. */

        if (enc->cpr > 0.0f && dt_sec > 0.0f) {
            int32_t max_delta = (int32_t)((MAX_WHEEL_RPM * 2.0f * enc->cpr * dt_sec) / 60.0f);
            if (max_delta < 1) {
                max_delta = 1;
            }
            if (delta > max_delta || delta < -max_delta) {
                /* Delta phi vật lý: bỏ mẫu, decay RPM theo dt, nhưng vẫn advance
                 * cửa sổ và chốt fault theo cùng quy tắc 2 cửa sổ xấu liên tiếp.
                 * bad_window=1 bất kể transition_seen/seen_levels vì delta vượt
                 * giới hạn vật lý đã là bằng chứng tín hiệu xấu rõ ràng. */
                float decay = 0.7f;
                if (dt_sec > 0.0f) {
                    /* ~0.7 tại 10ms; chậm hơn nếu dt nhỏ, nhanh hơn nếu dt lớn. */
                    decay = 1.0f - (0.3f * (dt_sec / 0.01f));
                    if (decay < 0.0f) decay = 0.0f;
                    if (decay > 0.99f) decay = 0.99f;
                }
                enc->bad_sample_seen = 1u;
                enc->last_delta = 0;
                enc->rpm *= decay;
                enc->last_count = current;
                if (enc->timer != NULL) {
                    enc->count = current;
                } else {
                    /* EXTI/software count: resync last_count đã đủ, không đụng count. */
                }
                enc->signal_window_ms += step_ms;
                if (enc->signal_window_ms >= ENCODER_NO_FEEDBACK_MS) {
                    close_signal_window(enc, 1u);
                }
                continue;
            }
        }

        observe_levels(enc);
        if (delta != 0) {
            enc->transition_seen = 1u;
        }

        enc->signal_window_ms += step_ms;
        if (enc->signal_window_ms >= ENCODER_NO_FEEDBACK_MS) {
            uint8_t bad_window = enc->bad_sample_seen;
            if (enc->transition_seen && (enc->seen_levels & 0x0Fu) != 0x0Fu) {
                bad_window = 1u;
            }
            close_signal_window(enc, bad_window);
        }

        if (enc->timer != NULL) {
            enc->count = current;
        }
        enc->last_count = current;
        enc->last_delta = delta;

        if (enc->cpr > 0.0f && dt_sec > 0.0f) {
            float rpm_new = ((float)delta * 60.0f) / (enc->cpr * dt_sec);
            if (fabsf(rpm_new) < 2.0f) {
                rpm_new = 0.0f;
            }
            /* IIR nhẹ để giảm nhiễu đếm giả (đặc biệt khi đứng yên). */
            enc->rpm = (enc->rpm * 0.5f) + (rpm_new * 0.5f);
        } else {
            enc->rpm = 0.0f;
        }
    }
}

int32_t encoder_get_count(MotorId id)
{
    Encoder *enc = get_encoder(id);
    return enc == NULL ? 0 : (int32_t)enc->count;
}

int32_t encoder_get_delta(MotorId id)
{
    Encoder *enc = get_encoder(id);
    return enc == NULL ? 0 : (int32_t)enc->last_delta;
}

float encoder_get_rpm(MotorId id)
{
    Encoder *enc = get_encoder(id);
    return enc == NULL ? 0.0f : enc->rpm;
}

uint8_t encoder_get_signal_fault(MotorId id)
{
    Encoder *enc = get_encoder(id);
    return enc == NULL ? 0u : enc->signal_fault;
}

void encoder_clear_signal_fault(MotorId id)
{
    Encoder *enc = get_encoder(id);
    if (enc != NULL) {
        enc->signal_fault = 0u;
        enc->bad_windows = 0u;
        enc->seen_levels = 0u;
        enc->transition_seen = 0u;
        enc->bad_sample_seen = 0u;
        enc->signal_window_ms = 0u;
    }
}

void encoder_reset_signal_window(MotorId id)
{
    Encoder *enc = get_encoder(id);
    if (enc != NULL) {
        enc->seen_levels = 0u;
        enc->transition_seen = 0u;
        enc->bad_sample_seen = 0u;
        enc->signal_window_ms = 0u;
    }
}

void encoder_reset(MotorId id)
{
    Encoder *enc = get_encoder(id);
    uint32_t primask;

    if (enc == NULL) {
        return;
    }

    if (enc->timer != NULL) {
        __HAL_TIM_SET_COUNTER(enc->timer, 0);
    } else {
        primask = __get_PRIMASK();
        __disable_irq();
        enc->count = 0;
        if (primask == 0u) {
            __enable_irq();
        }
    }

    enc->count = 0;
    enc->last_count = 0;
    enc->last_delta = 0;
    enc->rpm = 0.0f;
    enc->seen_levels = 0u;
    enc->transition_seen = 0u;
    enc->bad_sample_seen = 0u;
    enc->signal_fault = 0u;
    enc->bad_windows = 0u;
    enc->signal_window_ms = 0u;
    enc->prev_state = read_state(enc);
}
