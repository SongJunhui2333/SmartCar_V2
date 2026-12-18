#ifndef VOFA_TUNING_H
#define VOFA_TUNING_H

/* Main-loop only. Init after Servo_Pid_Init; Apply before steering each image. */
void Vofa_Tuning_Init(void);
void Vofa_Tuning_Poll(void);
/* Consume a parked-servo command event and resolve its angle in the main loop. */
int Vofa_Tuning_TakeServoUpdate(void);
float Vofa_Tuning_StoppedServoAngle(float follow_angle);
/* Main-loop immediate stop command; also cancels a timed reverse pulse. */
void Vofa_Tuning_StopMotors(void);
/* Main-loop autonomous stop with the configured forward delay and reverse duration. */
void Vofa_Tuning_StopForTrack(void);
void Vofa_Tuning_ApplyPending(void);
void Vofa_Tuning_Publish(float mid_error, float left_edge, float right_edge, float servo_angle);

#endif
