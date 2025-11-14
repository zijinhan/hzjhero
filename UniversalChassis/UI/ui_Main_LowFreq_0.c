//
// Created by RM UI Designer
//

#include "ui_Main_LowFreq_0.h"

#define FRAME_ID 1
#define GROUP_ID 1
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_Main_LowFreq_0;
ui_interface_round_t *ui_Main_LowFreq_AimingCenter = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[0]);
ui_interface_round_t *ui_Main_LowFreq_IndicatorBox = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[1]);
ui_interface_round_t *ui_Main_LowFreq_IndicatorSpin = (ui_interface_round_t *)&(ui_Main_LowFreq_0.data[2]);
ui_interface_number_t *ui_Main_LowFreq_NumberRivalHP = (ui_interface_number_t *)&(ui_Main_LowFreq_0.data[3]);
ui_interface_rect_t *ui_Main_LowFreq_RES1 = (ui_interface_rect_t *)&(ui_Main_LowFreq_0.data[4]);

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

    ui_Main_LowFreq_AimingCenter->figure_tpye = 2;
    ui_Main_LowFreq_AimingCenter->layer = 1;
    ui_Main_LowFreq_AimingCenter->r = 10;
    ui_Main_LowFreq_AimingCenter->start_x = 960;
    ui_Main_LowFreq_AimingCenter->start_y = 500;
    ui_Main_LowFreq_AimingCenter->color = 1;
    ui_Main_LowFreq_AimingCenter->width = 2;

    ui_Main_LowFreq_IndicatorBox->figure_tpye = 2;
    ui_Main_LowFreq_IndicatorBox->layer = 1;
    ui_Main_LowFreq_IndicatorBox->r = 10;
    ui_Main_LowFreq_IndicatorBox->start_x = 900;
    ui_Main_LowFreq_IndicatorBox->start_y = 150;
    ui_Main_LowFreq_IndicatorBox->color = 1;
    ui_Main_LowFreq_IndicatorBox->width = 10;

    ui_Main_LowFreq_IndicatorSpin->figure_tpye = 2;
    ui_Main_LowFreq_IndicatorSpin->layer = 1;
    ui_Main_LowFreq_IndicatorSpin->r = 10;
    ui_Main_LowFreq_IndicatorSpin->start_x = 900;
    ui_Main_LowFreq_IndicatorSpin->start_y = 100;
    ui_Main_LowFreq_IndicatorSpin->color = 1;
    ui_Main_LowFreq_IndicatorSpin->width = 10;

    ui_Main_LowFreq_NumberRivalHP->figure_tpye = 6;
    ui_Main_LowFreq_NumberRivalHP->layer = 1;
    ui_Main_LowFreq_NumberRivalHP->font_size = 30;
    ui_Main_LowFreq_NumberRivalHP->start_x = 620;
    ui_Main_LowFreq_NumberRivalHP->start_y = 520;
    ui_Main_LowFreq_NumberRivalHP->color = 2;
    ui_Main_LowFreq_NumberRivalHP->number = 0;
    ui_Main_LowFreq_NumberRivalHP->width = 3;

    ui_Main_LowFreq_RES1->figure_tpye = 1;
    ui_Main_LowFreq_RES1->layer = 1;
    ui_Main_LowFreq_RES1->start_x = 50;
    ui_Main_LowFreq_RES1->start_y = 50;
    ui_Main_LowFreq_RES1->color = 0;
    ui_Main_LowFreq_RES1->width = 0;
    ui_Main_LowFreq_RES1->end_x = 100;
    ui_Main_LowFreq_RES1->end_y = 100;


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
