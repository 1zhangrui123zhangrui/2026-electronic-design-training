#include "vofa_telemetry.h"
#include <stdio.h>
#include <string.h>

bool VOFA_Init(VOFA_Handle *h, HC05_Handle *transport,
               VOFA_Protocol protocol, uint32_t timeout_ms)
{
    if (h == NULL || transport == NULL || !transport->initialized ||
        (protocol != VOFA_PROTOCOL_FIREWATER && protocol != VOFA_PROTOCOL_JUSTFLOAT) ||
        timeout_ms == 0U) return false;
    h->transport = transport;
    h->protocol = protocol;
    h->timeout_ms = timeout_ms;
    h->sent_frames = h->failed_frames = 0U;
    h->initialized = true;
    return true;
}

static bool VOFA_SendFireWater(VOFA_Handle *h, const VOFA_Frame *f)
{
    char buffer[192];
    int length = snprintf(buffer, sizeof(buffer),
        "%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%.1f,%.0f\r\n",
        f->target_speed_mps, f->car_speed_mps, f->left_speed_mps,
        f->right_speed_mps, f->target_yaw_deg, f->current_yaw_deg,
        f->battery_voltage, f->left_duty_percent, f->right_duty_percent,
        f->car_state);
    if (length <= 0 || (size_t)length >= sizeof(buffer)) return false;
    return HC05_Send(h->transport, (const uint8_t *)buffer,
                     (uint16_t)length, h->timeout_ms) == HC05_OK;
}

static bool VOFA_SendJustFloat(VOFA_Handle *h, const VOFA_Frame *f)
{
    float channels[10] = {
        f->target_speed_mps, f->car_speed_mps, f->left_speed_mps,
        f->right_speed_mps, f->target_yaw_deg, f->current_yaw_deg,
        f->battery_voltage, f->left_duty_percent, f->right_duty_percent,
        f->car_state
    };
    uint8_t packet[sizeof(channels) + 4U];
    static const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
    memcpy(packet, channels, sizeof(channels));
    memcpy(&packet[sizeof(channels)], tail, sizeof(tail));
    return HC05_Send(h->transport, packet, (uint16_t)sizeof(packet),
                     h->timeout_ms) == HC05_OK;
}

bool VOFA_SendFrame(VOFA_Handle *h, const VOFA_Frame *frame)
{
    bool success;
    if (h == NULL || frame == NULL || !h->initialized) return false;
    success = h->protocol == VOFA_PROTOCOL_FIREWATER
                  ? VOFA_SendFireWater(h, frame)
                  : VOFA_SendJustFloat(h, frame);
    if (success) ++h->sent_frames;
    else ++h->failed_frames;
    return success;
}
