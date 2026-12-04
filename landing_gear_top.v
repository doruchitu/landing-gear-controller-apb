`timescale 1ns/1ps

module landing_gear_top (
    input clk_i,
    input rst_ni,

    //interfata APB
    input         psel_i,       //selectie periferic pe APB 
    input         penable_i,    //validare accesare APB
    input         pwrite_i,     //sensul de transfer, 1 = write, 0 = read
    input  [3:0]  paddr_i,      //adresa reg accesat
    input  [15:0] pwdata_i,     //date de intrare 
    output [15:0] prdata_o,     //date de iesire
    output        pready_o,     //confirma transfer terminat
    output        pslverr_o,    //eroare la transfer APB

    //intrari de la senzorii de zbor
    input        flight_data_valid_i, //zice daca datele de viteza si altitudine sunt valide
    input [15:0] altitude_i,          //altitudine curenta a avionului
    input [15:0] speed_i,             //viteza curenta a avionului

    //interfata de control
    input        lever_down_i,          //comanda data de pilot, 1 = coborare, 0 = ridicare
    input        on_ground_i,           //senzor avion la sol
    input [2:0]  wheel_up_locked_i,     //senzor blocare roti sus
    input [2:0]  wheel_down_locked_i,   //senzor blocare roti jos
    output       retract_valve_o,       //valva hidraulica de retragere
    output       extend_valve_o,        //valva hidraulica de extindere
    output       doors_open_o,          //deschidere usi tren aterizare
    output       fault_o,               //defectiune
    output [2:0] green_light_o,         //cele 3 leduri verzi care indica ca trenul este coborat si blocat
    output       red_light_o,           //ledul rosu indica eroare sau tranzitie in desfasurare
    output       gear_warning_o         //alarma de viteza/alt scazuta cu trenul necoborat
);

`include "landing_gear_params.vh"

//fire pt conectarea modulelor
wire [15:0] ctl_reg_w;          //magistrala reg de control 
wire [15:0] move_timeout_reg_w; //prag de timeout configurat
wire [15:0] alt_thr_reg_w;      //prag de altitudine configurat
wire [15:0] speed_thr_reg_w;    //prag de viteza configurat
wire [15:0] status_reg_w;       //stare si erori
wire [15:0] gear_cycles_reg_w;  //contor cicluri complete
wire        warning_active_w;   //starea alarma
wire [2:0]  fsm_state_w;        //starea curenta a FSM

//extrage starea curenta a FSM din bitii MSB ai reg
assign fsm_state_w = status_reg_w[15:13];

//instantierea APB
apb_slave u_apb_slave (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .psel_i             (psel_i),
    .penable_i          (penable_i),
    .pwrite_i           (pwrite_i),
    .paddr_i            (paddr_i),
    .pwdata_i           (pwdata_i),
    .prdata_o           (prdata_o),   
    .pready_o           (pready_o),
    .pslverr_o          (pslverr_o),
    .ctl_reg_o          (ctl_reg_w),
    .move_timeout_reg_o (move_timeout_reg_w),
    .alt_thr_reg_o      (alt_thr_reg_w),
    .speed_thr_reg_o    (speed_thr_reg_w),
    .status_reg_i       (status_reg_w),
    .gear_cycles_reg_i  (gear_cycles_reg_w),
    .on_ground_i        (on_ground_i)
);

//instantierea FSM
landing_gear_fsm u_fsm (
    .clk_i               (clk_i),
    .rst_ni              (rst_ni),
    .lever_down_i        (lever_down_i),
    .on_ground_i         (on_ground_i),
    .wheel_up_locked_i   (wheel_up_locked_i),
    .wheel_down_locked_i (wheel_down_locked_i),
    .ctl_reg_i           (ctl_reg_w),
    .move_timeout_reg_i  (move_timeout_reg_w),
    .warning_active_i    (warning_active_w),
 
    .retract_valve_o     (retract_valve_o),
    .extend_valve_o      (extend_valve_o),
    .doors_open_o        (doors_open_o),
    .fault_o             (fault_o),
    .green_light_o       (green_light_o),
    .red_light_o         (red_light_o),
 
    .status_reg_o        (status_reg_w),
    .gear_cycles_reg_o   (gear_cycles_reg_w)
);

//instantierea modulului de avertizare
warning_system u_warning (
    .clk_i               (clk_i),
    .rst_ni              (rst_ni),
    .flight_data_valid_i (flight_data_valid_i),
    .altitude_i          (altitude_i),
    .speed_i             (speed_i),
    .alt_thr_reg_i       (alt_thr_reg_w),
    .speed_thr_reg_i     (speed_thr_reg_w),
    .mute_warn_i         (ctl_reg_w[13]),
    .fsm_state_i         (fsm_state_w),
    .gear_warning_o      (gear_warning_o)
);

//iesirea de alarma conectata in FSM pt raport in reg status
assign warning_active_w = gear_warning_o;

endmodule