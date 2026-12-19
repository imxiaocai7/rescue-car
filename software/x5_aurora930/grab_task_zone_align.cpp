// 用 VS Code 编辑并保存。在控制台选择本文件后运行。
// 分区投送测试版。运行前确认 major_color。送达后仍需手动停止。

void task() {
    printf("start");
    int id = 0;
    int color;
    double x;
    double y;
    double depth_mm;
    int major_color=0;  //0=red,1=blue;
    while (1) {
        gripper(0);
        int turns = 0;
        double previous_error = 0;
        double gain = 1;
        int failed = 0;
        while(1)
        {
            if(search_item(id, color, x, y, depth_mm,0))
            {
                double error = x - 0.5 * screen_x;
                printf("ITEM c=%d x=%.3f err=%.3f d=%.0f",color,x,error,depth_mm);
                if(abs(error)>0.08){
                    if(turns>=8){
                        motor(0,0);
                        printf("ALIGN STOP err=%.3f",error);
                        failed=1;
                        break;
                    }
                    if(error*previous_error<0){
                        gain=gain*0.6;
                    }
                    double pulse=600*abs(error)*gain;
                    if(pulse>160){pulse=160;}
                    if(pulse<45){pulse=45;}
                    double pwm=63*error/abs(error);
                    printf("TURN L=%.0f R=%.0f ms=%.0f",-pwm,pwm,pulse);
                    motor(-pwm,pwm);
                    delay(pulse);
                    motor(0,0);
                    delay(450);
                    previous_error=error;
                    turns=turns+1;
                }
                else{
                    if(depth_mm<=0){
                        motor(0,0);
                        printf("NO DEPTH");
                        failed=1;
                        break;
                    }
                    printf("fixed");
                    motor(80,80);
                    delay(abs(depth_mm * 1.85));//原临界值1.8
                    motor(0,0);
                    gripper(90);    //闭合夹爪
                    break;
                }
            }
            else
            {
                // 对准测试时无目标先停，避免丢帧后突然直行。
                motor(0,0);
                printf("WAIT ITEM");
                delay(300);
            }
        }
        if(failed){break;}
        printf("finish ");   //完成一次抓取任务

        // 只在抓取完成后选择本方投送区。major_color 为 0 红方、1 蓝方。
        int item_color = color;
        int zone_id;
        int zone_color;
        double x1; double y1; double x2; double y2;
        double target_x; double target_y;
        if(item_color != GREEN && item_color != BLACK && item_color != ORANGE)
        {
            motor(0,0);
            printf("No delivery for item=%d", item_color);
            break;
        }
        while(1)
        {
            if(search_zone(zone_id, zone_color, x1, y1, x2, y2, 0, major_color))
            {
                if(item_color == ORANGE)
                {
                    target_x = x2;
                    target_y = y2;
                }
                else
                {
                    target_x = x1;
                    target_y = y1;
                }
                printf("item=%d team=%d target=(%.3f,%.3f)", item_color, zone_color, target_x, target_y);
                double error = target_x - 0.5 * screen_x;
                // 远处两个中心很近时，避免把隔板当成已对准。
                if(abs(error)>0.08 || abs(error)>0.4*(x2-x1)){
                    double rpm = 63 * error/abs(error);
                    motor(-rpm, rpm);
                    delay(500 * abs(error/(0.5*screen_x)));
                    motor(rpm, -rpm);
                    delay(40);
                    motor(0, 0);
                    delay(2000);
                }
                else{
                    printf("fixed");
                    motor(80,80);
                    delay(1000);//原临界值1.8
                    motor(0,0);
                }
            }
            else
            {
                //到处走，找安全区
                motor(80,-80);
                delay(1000);
                motor(0,0);
            }
        }
        delay(5000);
    }
    motor(0, 0);
}
