#include "game_logic.h"
#include "arm_control.h"
#include "blinky.h"
#include "drive_system.h"

enum State {
    PET_1,
    PET_2,
    PET_3,
    PET_4,
    PET_5,
    PET_6,
    PET_7
};

/**
 * <----- STATE MACHINE SUDO CODE START ------>
 * 
 * PET_1 state: 
 * -> line follow until pet detection triggers
 * -> detect pet percisely and grab
 * -> hold pet and line follow until window
 * -> drop pet out window
 * -> go to next state
 * 
 * PET_2 state:
 * -> line_follow until pet detection triggers
 * -> detect pet percissely and grab
 * -> drop pet out window
 * -> go to next state
 * 
 * PET_3 state:
 * -> raise arm to 6" and line follow until pet detection triggers
 * -> detect pet percisely and grab
 * -> launch pet
 * -> go to next state 
 * 
 * PET_4 state:
 * -> raise arm to 6" and line follow until pet detection triggers
 * -> detect pet EXTRA percisely and grab
 * -> launch pet
 * -> go to next state
 * 
 * PET_5 state:
 * -> raise arm to 2" and line folow until pet detection triggers
 * -> detect pet percisely and grab
 * -> launch pet
 * -> set next state
 * 
 * PET_6 state:
 * -> raise arm to 2" and line folow until pet detection triggers
 * -> detect pet percisely and grab
 * -> launch pet
 * -> set next state
 * 
 * PET_7 state:
 * -> line follow until line lost
 * -> drive full speed and slightly right over rubble
 * -> turn right until line detected
 * -> raise arm to 4" and line follow until pet detection triggers
 * -> detect percisely and grab
 * -> launch pet
 * -> victory dance
 * 
 * <----- STATE MACHINE SUDO CODE END -------->
 */
void game_logic_start(void) {

    // Initialize in pet 1 state
    enum State state = PET_1;

    for (;;) {

        switch (state)
        {
        case PET_1:
            // Insert code
            break;

        case PET_2:
            // Insert code
            break;

        case PET_3:
            // Insert code
            break;

        case PET_4:
            // Insert code
            break;
        
        case PET_5:
            // Insert code
            break;

        case PET_6:
            // Insert code
            break;

        case PET_7:
            // Insert code
            break;

        default:
            break;
        }
    }
}
