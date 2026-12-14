// 用 VS Code 编辑并保存。在控制台选择本文件后运行。
// 默认只对准目标。推进距离和夹爪动作按实物调试后加入。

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
        while(1)
        {
            if(search_item(id, color, x, y, depth_mm,0))
            {
                printf("depth=%.0f mm", depth_mm);
                double error = x - 0.5 * screen_x;
                if(abs(error)>0.08){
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
                    delay(abs(depth_mm * 1.85));//原临界值1.8
                    motor(0,0);
                    gripper(90);    //闭合夹爪
                    break;
                }
            }
            else
            {
                //到处走，找物块
                motor(100,100);
                delay(1000);
                motor(0,0);
                motor(70,-70);
            }
        }
        printf("finish ");   //完成一次抓取任务

        //找安全区
        while(1)
        {
            if(search_zone(id, color, x, y,0))
            {
                printf("depth=%.0f mm", depth_mm);
                double error = x - 0.5 * screen_x;
                if(abs(error)>0.08){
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
