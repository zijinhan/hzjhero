//
// Created by RM UI Designer
//

#include "ui_Main_Static1_0.h"

#define FRAME_ID 1
#define GROUP_ID 5
#define START_ID 0
#define OBJ_NUM 5
#define FRAME_OBJ_NUM 5

CAT(ui_, CAT(FRAME_OBJ_NUM, _frame_t)) ui_Main_Static1_0;
ui_interface_round_t *ui_Main_Static1_Self = (ui_interface_round_t *)&(ui_Main_Static1_0.data[0]);
ui_interface_line_t *ui_Main_Static1_LineCarRight = (ui_interface_line_t *)&(ui_Main_Static1_0.data[1]);
ui_interface_line_t *ui_Main_Static1_LineCarLeft = (ui_interface_line_t *)&(ui_Main_Static1_0.data[2]);
ui_interface_rect_t *ui_Main_Static1_RES1 = (ui_interface_rect_t *)&(ui_Main_Static1_0.data[3]);
ui_interface_rect_t *ui_Main_Static1_RES2 = (ui_interface_rect_t *)&(ui_Main_Static1_0.data[4]);

void _ui_init_Main_Static1_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Static1_0.data[i].figure_name[0] = FRAME_ID;
        ui_Main_Static1_0.data[i].figure_name[1] = GROUP_ID;
        ui_Main_Static1_0.data[i].figure_name[2] = i + START_ID;
        ui_Main_Static1_0.data[i].operate_tpyel = 1;
    }
    for (int i = OBJ_NUM; i < FRAME_OBJ_NUM; i++) {
        ui_Main_Static1_0.data[i].operate_tpyel = 0;
    }

    ui_Main_Static1_Self->figure_tpye = 2;
    ui_Main_Static1_Self->layer = 2;
    ui_Main_Static1_Self->r = 15;
    ui_Main_Static1_Self->start_x = 1665;
    ui_Main_Static1_Self->start_y = 690;
    ui_Main_Static1_Self->color = 3;
    ui_Main_Static1_Self->width = 5;

    ui_Main_Static1_LineCarRight->figure_tpye = 0;
    ui_Main_Static1_LineCarRight->layer = 2;
    ui_Main_Static1_LineCarRight->start_x = 1338;
    ui_Main_Static1_LineCarRight->start_y = 0;
    ui_Main_Static1_LineCarRight->end_x = 1150;
    ui_Main_Static1_LineCarRight->end_y = 270;
    ui_Main_Static1_LineCarRight->color = 0;
    ui_Main_Static1_LineCarRight->width = 2;

    ui_Main_Static1_LineCarLeft->figure_tpye = 0;
    ui_Main_Static1_LineCarLeft->layer = 2;
    ui_Main_Static1_LineCarLeft->start_x = 590;
    ui_Main_Static1_LineCarLeft->start_y = 0;
    ui_Main_Static1_LineCarLeft->end_x = 778;
    ui_Main_Static1_LineCarLeft->end_y = 270;
    ui_Main_Static1_LineCarLeft->color = 0;
    ui_Main_Static1_LineCarLeft->width = 2;

    ui_Main_Static1_RES1->figure_tpye = 1;
    ui_Main_Static1_RES1->layer = 2;
    ui_Main_Static1_RES1->start_x = 50;
    ui_Main_Static1_RES1->start_y = 50;
    ui_Main_Static1_RES1->color = 0;
    ui_Main_Static1_RES1->width = 0;
    ui_Main_Static1_RES1->end_x = 100;
    ui_Main_Static1_RES1->end_y = 100;

    ui_Main_Static1_RES2->figure_tpye = 1;
    ui_Main_Static1_RES2->layer = 2;
    ui_Main_Static1_RES2->start_x = 50;
    ui_Main_Static1_RES2->start_y = 50;
    ui_Main_Static1_RES2->color = 0;
    ui_Main_Static1_RES2->width = 0;
    ui_Main_Static1_RES2->end_x = 100;
    ui_Main_Static1_RES2->end_y = 100;


    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Static1_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Static1_0, sizeof(ui_Main_Static1_0));
}

void _ui_update_Main_Static1_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Static1_0.data[i].operate_tpyel = 2;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Static1_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Static1_0, sizeof(ui_Main_Static1_0));
}

void _ui_remove_Main_Static1_0() {
    for (int i = 0; i < OBJ_NUM; i++) {
        ui_Main_Static1_0.data[i].operate_tpyel = 3;
    }

    CAT(ui_proc_, CAT(FRAME_OBJ_NUM, _frame))(&ui_Main_Static1_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_Static1_0, sizeof(ui_Main_Static1_0));
}
