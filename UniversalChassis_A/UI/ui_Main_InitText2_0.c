//
// Created by RM UI Designer
//

#include "ui_Main_InitText2_0.h"
#include "string.h"

#define FRAME_ID 1
#define GROUP_ID 4
#define START_ID 0

ui_string_frame_t ui_Main_InitText2_0;

ui_interface_string_t* ui_Main_InitText2_TextSpin = &ui_Main_InitText2_0.option;

void _ui_init_Main_InitText2_0() {
    ui_Main_InitText2_0.option.figure_name[0] = FRAME_ID;
    ui_Main_InitText2_0.option.figure_name[1] = GROUP_ID;
    ui_Main_InitText2_0.option.figure_name[2] = START_ID;
    ui_Main_InitText2_0.option.operate_tpyel = 1;
    ui_Main_InitText2_0.option.figure_tpye = 7;
    ui_Main_InitText2_0.option.layer = 0;
    ui_Main_InitText2_0.option.font_size = 25;
    ui_Main_InitText2_0.option.start_x = 960;
    ui_Main_InitText2_0.option.start_y = 175;
    ui_Main_InitText2_0.option.color = 0;
    ui_Main_InitText2_0.option.str_length = 11;
    ui_Main_InitText2_0.option.width = 5;
    strcpy(ui_Main_InitText2_TextSpin->string, "SPIN\nBOX\nFB");

    ui_proc_string_frame(&ui_Main_InitText2_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_InitText2_0, sizeof(ui_Main_InitText2_0));
}

void _ui_update_Main_InitText2_0() {
    ui_Main_InitText2_0.option.operate_tpyel = 2;

    ui_proc_string_frame(&ui_Main_InitText2_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_InitText2_0, sizeof(ui_Main_InitText2_0));
}

void _ui_remove_Main_InitText2_0() {
    ui_Main_InitText2_0.option.operate_tpyel = 3;

    ui_proc_string_frame(&ui_Main_InitText2_0);
    SEND_MESSAGE((uint8_t *) &ui_Main_InitText2_0, sizeof(ui_Main_InitText2_0));
}
