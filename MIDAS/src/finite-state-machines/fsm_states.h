#pragma once

#include <cstdint>

/**
 * @enum FSMState
 *
 * @brief Enum for the different FSM states
*/

enum FSMState {
    STATE_SAFE      = 0,                // SAFE state
    STATE_PYRO_TEST = 1,                // Unsafe pyro testing state (accepts pyro firing commands)
    STATE_ARMED     = 2,                // State when the rocket is on pad and able to detect launch
    STATE_BOOST     = 3,                // State when the rocket is under acceleration from a motor
    STATE_COAST     = 4,                // State when the rocket is coasting between or after motor burns
    STATE_DROGUE    = 5,                // State when the rocket is descending under drogue chute after apogee
    STATE_MAIN      = 6,                // State when the rocket is descending under main chute after a set altitude
    STATE_LANDED    = 7,                // State when the rocket is landed
    FSM_STATE_COUNT = 8                 // used to get the total number of fsm states so we can assert that the fsm will fit in 4 bits
};

struct FSMData {
    FSMState state;
    uint8_t current_motor;
};
