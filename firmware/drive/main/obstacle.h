#include <stdbool.h>
#define STOP_MM 250 // closer than this: obstacle
#define CLEAR_MM 300 //must be farther than this to clear
#define CONFIRM 3 //readings in a row before changing

static bool obstacle_update(int distance_mm, int status) {
    static bool blocked = false; 
    static int count = 0; 
    bool valid = (status == 0);
    bool change = blocked ? (!valid || distance_mm > CLEAR_MM) : (valid && distance_mm < STOP_MM);
    count = change ? count + 1 : 0;
    if (count >= CONFIRM) {
        blocked = !blocked;
        count = 0;
    }
    return blocked;
}