#ifndef CAR_STATE_MACHINE_H
#define CAR_STATE_MACHINE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define CAR_SPEED_LEVEL_COUNT 5U

typedef enum { CAR_STATE_STANDBY = 0, CAR_STATE_READY, CAR_STATE_FORWARD, CAR_STATE_REVERSE, CAR_STATE_BRAKING, CAR_STATE_FAULT } Car_State;
typedef enum { CAR_FAULT_NONE = 0, CAR_FAULT_LOW_BATTERY, CAR_FAULT_DRIVER, CAR_FAULT_IMU, CAR_FAULT_COMMUNICATION, CAR_FAULT_USER } Car_Fault;

typedef struct {
    float speed_level_mps[CAR_SPEED_LEVEL_COUNT];
    uint32_t minimum_zero_target_ms;
} CarState_Config;

typedef struct {
    CarState_Config config;
    Car_State state;
    Car_Fault fault;
    uint8_t speed_level;
    int8_t pending_direction;
    uint32_t zero_target_started_ms;
    bool initialized;
} CarState_Handle;

bool CarState_Init(CarState_Handle *handle, const CarState_Config *config);
bool CarState_Enable(CarState_Handle *handle);
bool CarState_CommandForward(CarState_Handle *handle, uint32_t now_ms);
bool CarState_CommandReverse(CarState_Handle *handle, uint32_t now_ms);
bool CarState_CommandStop(CarState_Handle *handle, uint32_t now_ms);
bool CarState_SetSpeedLevel(CarState_Handle *handle, uint8_t level_1_to_5);
void CarState_Update(CarState_Handle *handle, uint32_t now_ms);
void CarState_SetFault(CarState_Handle *handle, Car_Fault fault);
bool CarState_ClearFault(CarState_Handle *handle);
float CarState_GetTargetSpeed(const CarState_Handle *handle);
bool CarState_IsStopping(const CarState_Handle *handle);

#ifdef __cplusplus
}
#endif
#endif
