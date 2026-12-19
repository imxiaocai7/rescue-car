// 用 VS Code 编辑并保存。在控制台选择本文件后运行。
// 默认只对准目标。推进距离和夹爪动作按实物调试后加入。

void motor(double left, double right)
{
    // 累计圈数每差 0.1 圈，系数 2.0 会将领先轮 PWM 降低 20%。
    double gain = 0.7;
    // 相对于该轮原始 PWM 的最大降幅（百分比）。填 0 可关闭补偿。
    double max_cut_percent = 40;
    motor_balanced(left, right, gain, max_cut_percent);
}

void move(int tim,int spd)
{
    motor(spd,spd);
    delay(tim);
    motor(-70,-70);
    delay(50);
    motor(0,0);
}
void turn(int tim,int spd)
{
    if(tim<200) { tim=200; }
    motor(spd,-spd);
    delay(tim);
    motor(-spd,spd);
    delay(1);
    motor(0,0);
}

double wheel_pwm_step(double target, double actual, double previous, double start_pwm, double limit_pwm, double gain)
{
    if(target == 0) { return 0; }
    double direction = 1;
    if(target < 0) { direction = -1; }
    double pwm = abs(previous);
    if(previous * target <= 0)
    {
        pwm = start_pwm;
    }
    else
    {
        // 用目标方向上的实际轮速算误差，再把增量加到上次 PWM。
        pwm = pwm + gain * (abs(target) - direction * actual);
    }
    if(pwm < 0) { pwm = 0; }
    if(pwm > limit_pwm) { pwm = limit_pwm; }
    return direction * pwm;
}

int motor_rpm(double left, double right)
{
    // 起步 PWM（%）。从零输出起步时使用，调大更容易起转，也更容易冲过头。
    double start_pwm = 40;
    // 单轮 PWM 上限（%）。输出还受控制台底盘上限约束。
    double limit_pwm = 85;
    // 轮速每差 1 RPM，每次收到新反馈就调整这么多个 PWM 百分点。
    double gain = 0.3;

    if(left == 0 && right == 0)
    {
        motor(0, 0);
        return 1;
    }
    double actual_l;
    double actual_r;
    double previous_l;
    double previous_r;
    wheel_drive_feedback(actual_l, actual_r, previous_l, previous_r);
    // 换向前先撤掉输出，等两轮都降到 5 RPM 内，最多等 1 秒。
    if(left * previous_l < 0 || right * previous_r < 0 ||
       (left * actual_l < 0 && abs(actual_l) > 5) ||
       (right * actual_r < 0 && abs(actual_r) > 5))
    {
        motor(0, 0);
        double deadline = clock_ms() + 1000;
        while(abs(actual_l) > 5 || abs(actual_r) > 5)
        {
            if(clock_ms() >= deadline) { return 0; }
            wheel_drive_feedback(actual_l, actual_r, previous_l, previous_r);
        }
        previous_l = 0;
        previous_r = 0;
    }
    double pwm_l = wheel_pwm_step(left, actual_l, previous_l, start_pwm, limit_pwm, gain);
    double pwm_r = wheel_pwm_step(right, actual_r, previous_r, start_pwm, limit_pwm, gain);
    motor(pwm_l, pwm_r);
    return 1;
}

void move_point(double dis,double rad)
{
    // dis 为厘米，rad 为度。右转为正。编码器和轮速已经统一为车体前进为正。
    // 轮径 65 mm，每圈 1560 个计数。若实测距离有比例偏差，先核对这两个值。
    double ticks_per_mm = 1560.0 / (3.14159265 * 65.0);
    // 半轮距 120.22 mm。原地转角总是偏大或偏小时，可以用实测角度校准。
    double half_track_mm = 120.22;
    // 到位容差，单位是编码器计数。左右轮都进入此范围才算到位。
    double tolerance = 24;
    // 轮速下限和上限，单位 RPM。下限偏高容易过冲，偏低可能带不动。
    double min_rpm = 8;
    double max_rpm = 30;
    // 每剩 1 个计数，目标轮速增加这么多 RPM，之后还会受上下限约束。
    double kp_rpm = 0.2;
    // 每阶段最多迭代这么多次。循环次数不等于毫秒数。
    int max_samples = 240;

    double left_count;
    double right_count;
    double left_rpm;
    double right_rpm;

    // 转向按脉冲时间调角度，PWM 保持固定。每个脉冲之后重新测角度。
    double turn_pwm = 70;
    double turn_ms_per_deg = 5;
    double turn_min_ms = 30;
    double turn_max_ms = 120;
    // 实测指令 65° 转了约 90°，暂用这一次实测修正编码器转角估计。
    // 若复测得到新数据，填写 实测角度 / 指令角度。轮距和轮径保留实测值。
    double turn_angle_scale = 90.0 / 65.0;
    double turn_tolerance_deg = 2.5;
    double turn_brake_ms = 0;
    double turn_settle_ms = 150;
    int turn_max_pulses = 24;
    if(abs(rad) > turn_tolerance_deg)
    {
        motor(0, 0);
        wheel_feedback(left_count, right_count, left_rpm, right_rpm);
        double turn_start_l = left_count;
        double turn_start_r = right_count;
        double deg_per_count = turn_angle_scale * 180 / (3.14159265 * 2 * half_track_mm * ticks_per_mm);
        double turn_error = rad;
        int pulses = 0;
        while(abs(turn_error) > turn_tolerance_deg && pulses < turn_max_pulses)
        {
            double tim = abs(turn_error) * turn_ms_per_deg;
            if(tim < turn_min_ms) { tim = turn_min_ms; }
            if(tim > turn_max_ms) { tim = turn_max_ms; }
            double spd = turn_pwm;
            if(turn_error < 0) { spd = -spd; }
            // 沿用 turn() 的动作顺序，但这里需要执行不足 200 ms 的脉冲。
            motor(spd, -spd);
            delay(tim);
            motor(-spd, spd);
            delay(turn_brake_ms);
            motor(0, 0);
            delay(turn_settle_ms);
            wheel_feedback(left_count, right_count, left_rpm, right_rpm);
            double turned = ((left_count - turn_start_l) - (right_count - turn_start_r)) * deg_per_count;
            turn_error = rad - turned;
            pulses = pulses + 1;
        }
        if(abs(turn_error) > turn_tolerance_deg) { return; }
    }

    // 直行沿用原先的位置闭环和 motor_rpm。
    double target_l = dis * 10 * ticks_per_mm;
    double target_r = target_l;
    if(abs(target_l) >= 3 || abs(target_r) >= 3)
    {
        motor(0, 0);
        wheel_feedback(left_count, right_count, left_rpm, right_rpm);
        // 每阶段重新记录计数零点，后续只看相对本阶段起点的增量。
        double start_l = left_count;
        double start_r = right_count;
        int samples = 0;
        int reached = 0;
        while(samples < max_samples)
        {
            wheel_feedback(left_count, right_count, left_rpm, right_rpm);
            // 剩余计数 = 目标计数 - 已走计数。过冲后误差会反号。
            double err_l = target_l - (left_count - start_l);
            double err_r = target_r - (right_count - start_r);
            if(abs(err_l) <= tolerance && abs(err_r) <= tolerance)
            {
                reached = 1;
                break;
            }
            // 按剩余计数给轮速。某侧单独到位时，该侧轮速指令归零。
            double cmd_l = abs(err_l) * kp_rpm;
            double cmd_r = abs(err_r) * kp_rpm;
            if(cmd_l < min_rpm) { cmd_l = min_rpm; }
            if(cmd_r < min_rpm) { cmd_r = min_rpm; }
            if(cmd_l > max_rpm) { cmd_l = max_rpm; }
            if(cmd_r > max_rpm) { cmd_r = max_rpm; }
            if(err_l < 0) { cmd_l = -cmd_l; }
            if(err_r < 0) { cmd_r = -cmd_r; }
            if(abs(err_l) <= tolerance) { cmd_l = 0; }
            if(abs(err_r) <= tolerance) { cmd_r = 0; }
            // 轮速闭环负责调整 PWM。换向等待超时会返回失败并结束本次调用。
            if(!motor_rpm(cmd_l, cmd_r)) { return; }
            samples = samples + 1;
        }
        motor(0, 0);
        // 达到迭代上限仍未到位时，结束本次调用，由 task() 继续执行下一句。
        if(!reached) { return; }
    }
}

void task() {
    printf("start");
    gimbal(45);
    gimbal_tilt(110);


    // gripper(90);
    // move_point(0,45);
    // delay(1000);

    // motor(100,100);
    // delay(2000);
    // motor(0,0);

    int id = 0;
    int color;
    double x;
    double y;
    double depth_mm;
    int major_color=1;  //0=red,1=blue;
    int fix_color=-1;//0=org,1=blue,2=green,3=blk,-1=none
    int rolling_flag=1;
    double pose_x = 0;
    double pose_y = 0;
    double deg = 0;
    double angle=0;
    double last_err=-1;
    int mask=0b11111;
    
    while (1) {
    //     fix_color=-1;
    //     gripper(0);
    //     while(1)
    //     {
    //         last_err=-1;
    //         if(search_item(id, color, x, y, depth_mm,0,mask))
    //         {
    //             fix_color=color;
    //             printf("depth=%.0f mm", depth_mm);
    //             double error = x - 0.5 * screen_x;
    //             int cnt=0;

    //             if(abs(error)>0.08 && cnt<8){
    //                 double rpm = 63 * error/abs(error);
    //                 motor(-rpm, rpm);
    //                 delay(500 * abs(error/(0.5*screen_x)));
    //                 motor(rpm, -rpm);
    //                 delay(40);
    //                 motor(0, 0);
    //                 cnt++;
    //                 delay(1500);
    //             }
    //             else{
    //                 printf("fixed");
    //                 motor(80,80);
    //                 delay(abs(depth_mm * 2.55));//原临界值1.8
    //                 motor(0,0);
    //                 gripper(90);    //闭合夹爪

    //                 gimbal_tilt(180);
    //                 int num_item= item_count();//
    //                 if(num_item>1)
    //                 {
    //                     gripper(0);
    //                     motor(100,-100);
    //                     delay(150);
    //                     motor(-100,100);
    //                     delay(150);
    //                     motor(-100,-100);
    //                     delay(100);
    //                     motor(0,0);
    //                     gimbal_tilt(110);
    //                     continue;
    //                 }
    //                 gimbal_tilt(110);

    //                 if(rolling_flag)
    //                 {
    //                     motor(100,100);
    //                     delay(600);
                        
    //                     rolling_flag=0;
    //                     gripper(0);
    //                     mask=0b00100;
    //                     continue;
    //                 }

    //                 break;
    //             }
    //         }
    //         else
    //         {
    //             //到处走，找物块
    //             turn(300,-70);
    //             // move(100,-100);
    //             delay(400);
    //         }
    //     }
    //     printf("finish ");   //完成一次抓取任务

        // location();
        // navigate(1500,1500);
        // get_pose(pose_x, pose_y, deg);
        // navigate(2820, 1650);
        location();

        // bool ok = align_zone_left(1, 200);
        // if(ok) printf("ok");

        while(1)
        {
            target_angle(2820, 1650, angle);
            if(abs(angle)>=6)
            {
                double rpm = 63*angle/abs(angle);
                motor(rpm,-rpm);
                delay(200+abs(angle)*2.4);
                motor(-rpm, rpm);
                delay(40);
                motor(0, 0);
                delay(1200);
            }
            else
            {
                double dth=0;
                target_distance(2820, 1650, dth);
                if(dth>=700)
                {
                    move(400,80);
                }
                else if(dth>=200)
                {
                    //location();
                    move(200,80);
                }
                else
                {
                    move(200,100);
                    gripper(0);
                    break;
                }
            }

        }

        //找安全区
        // while(1)
        // {
        //     if(search_zone(zone_id, zone_color, x1, y1, x2, y2, 0,zone_depth_mm))
        //     {
        //         if(fix_color==0) {x=x1;y=y1;}
        //         else{x=x2;y=y2;}
                
        //         printf("depth=%.0f mm", zone_depth_mm);
        //         double error = x - 0.5 * screen_x;
        //         if(abs(error)>0.08){
        //             double rpm = 63 * error/abs(error);
        //             motor(-rpm, rpm);
        //             delay(500 * abs(error/(0.5*screen_x)));
        //             motor(rpm, -rpm);
        //             delay(40);
        //             motor(0, 0);
        //             delay(1200);
        //         }
        //         else{
        //             printf("fixed");
        //             if(zone_depth_mm>=800)
        //             {
        //                 printf("zone-800");
        //                 move(500,80);
        //             }
        //             else if(zone_depth_mm>=400)
        //             {
        //                 printf("zone-400");
        //                 gripper(0);
        //                 move(400,80);
                        
        //             }
        //             else if(zone_depth_mm!=-1)
        //             {
        //                 motor(80,80);
        //                 delay(500);
        //                 motor(0,0);
        //                 break;
        //             }   
        //         }
        //     }
        //     else
        //     {
        //         //到处走，找安全区
        //         turn(300,70);
        //         // move(100,-100);
        //         delay(1500);
        //     }
        // }

        //结束。倒车回头
        // motor(-100,-100);
        // delay(2000);
        // motor(80,-80);
        // delay(800);
        // motor(0,0);

        delay(5000);
    }
    motor(0, 0);
}
