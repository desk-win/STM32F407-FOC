#ifndef __ANGLE_CORRECT_H
#define __ANGLE_CORRECT_H


#include <stdint.h>

extern float angle_test_err;
extern uint8_t angle_err,angle_err_done;
extern float loganglebuf[4096];

void Open_Loop_Test(void);
void Dump_EncErr(void);


#endif
