#ifndef VOFA_TUNING_H
#define VOFA_TUNING_H

/* Main-loop only. Init after Servo_Pid_Init; Apply before steering each image. */
void Vofa_Tuning_Init(void);
void Vofa_Tuning_Poll(void);
/* Main-loop stop shared by the stop command and confirmed zebra finish. */
void Vofa_Tuning_StopMotors(void);
void Vofa_Tuning_ApplyPending(void);
void Vofa_Tuning_Publish(float mid_error, float left_edge, float right_edge, float servo_angle);

#endif
