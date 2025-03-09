//
// Created by RM UI Designer
//

#include "ui_Main_LowFreq_0.h"

#define FRAME_ID 1
#define GROUP_ID 0
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_Main_LowFreq_0;
ui_interface_round_t *ui_Main_LowFreq_IndicatorSpin = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[0]);
ui_interface_round_t *ui_Main_LowFreq_IndicatorBox = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[1]);
ui_interface_round_t *ui_Main_LowFreq_IndicatorInjureFeedback = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[2]);
ui_interface_round_t *ui_Main_LowFreq_AimingCenter = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[3]);
ui_interface_line_t *ui_Main_LowFreq_Res2 = (ui_interface_line_t *)&(ui_Main_LowFreq_0.data[4]);

void _ui_init_Main_LowFreq_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_LowFreq_0.data[i].figure_name[0] = FRAME_ID;
        ui_Main_LowFreq_0.data[i].figure_name[1] = GROUP_ID;
        ui_Main_LowFreq_0.data[i].figure_name[2] = i + START_ID;
        ui_Main_LowFreq_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_Main_LowFreq_0.data[i].operate_tpyel = 0;
    }

    ui_Main_LowFreq_IndicatorSpin->figure_tpye = 2;
    ui_Main_LowFreq_IndicatorSpin->layer = 3;
    ui_Main_LowFreq_IndicatorSpin->r = 10;
    ui_Main_LowFreq_IndicatorSpin->start_x = 925;
    ui_Main_LowFreq_IndicatorSpin->start_y = 160;
    ui_Main_LowFreq_IndicatorSpin->color = 1;
    ui_Main_LowFreq_IndicatorSpin->width = 10;

    ui_Main_LowFreq_IndicatorBox->figure_tpye = 2;
    ui_Main_LowFreq_IndicatorBox->layer = 3;
    ui_Main_LowFreq_IndicatorBox->r = 10;
    ui_Main_LowFreq_IndicatorBox->start_x = 925;
    ui_Main_LowFreq_IndicatorBox->start_y = 125;
    ui_Main_LowFreq_IndicatorBox->color = 1;
    ui_Main_LowFreq_IndicatorBox->width = 10;

    ui_Main_LowFreq_IndicatorInjureFeedback->figure_tpye = 2;
    ui_Main_LowFreq_IndicatorInjureFeedback->layer = 3;
    ui_Main_LowFreq_IndicatorInjureFeedback->r = 10;
    ui_Main_LowFreq_IndicatorInjureFeedback->start_x = 925;
    ui_Main_LowFreq_IndicatorInjureFeedback->start_y = 90;
    ui_Main_LowFreq_IndicatorInjureFeedback->color = 1;
    ui_Main_LowFreq_IndicatorInjureFeedback->width = 10;

    ui_Main_LowFreq_AimingCenter->figure_tpye = 2;
    ui_Main_LowFreq_AimingCenter->layer = 0;
    ui_Main_LowFreq_AimingCenter->r = 2;
    ui_Main_LowFreq_AimingCenter->start_x = 960;
    ui_Main_LowFreq_AimingCenter->start_y = 490;
    ui_Main_LowFreq_AimingCenter->color = 4;
    ui_Main_LowFreq_AimingCenter->width = 2;

    ui_Main_LowFreq_Res2->figure_tpye = 0;
    ui_Main_LowFreq_Res2->layer = 3;
    ui_Main_LowFreq_Res2->start_x = 0;
    ui_Main_LowFreq_Res2->start_y = 0;
    ui_Main_LowFreq_Res2->end_x = 0;
    ui_Main_LowFreq_Res2->end_y = 0;
    ui_Main_LowFreq_Res2->color = 0;
    ui_Main_LowFreq_Res2->width = 1;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_LowFreq_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_LowFreq_0, sizeof(ui_Main_LowFreq_0));
}

void _ui_update_Main_LowFreq_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_LowFreq_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_LowFreq_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_LowFreq_0, sizeof(ui_Main_LowFreq_0));
}

void _ui_remove_Main_LowFreq_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_LowFreq_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_LowFreq_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_LowFreq_0, sizeof(ui_Main_LowFreq_0));
}
