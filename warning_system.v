`timescale 1ns/1ps

module warning_system (
    input        clk_i,
    input        rst_ni,

    input        flight_data_valid_i, //zice daca datele de zbor (viteza si altitudine) sunt valide (1 = valid)
    input [15:0] altitude_i, //altitudine curenta
    input [15:0] speed_i, //viteza curenta

    input [15:0] alt_thr_reg_i, //prag de altitudine configurat prin APB
    input [15:0] speed_thr_reg_i, //prag viteza config prin APB
    input        mute_warn_i, //dezactivare temporara a alarmei
    input [2:0]  fsm_state_i, //stare curenta FSM

    output reg   gear_warning_o //semnal de alarma activ (1 = pericol)
);

`include "landing_gear_params.vh"

//pragul de altitudine sub care functia Mute este anulata automat
localparam CRITICAL_ALT = 16'd200;

always @(posedge clk_i or negedge rst_ni) begin
    if(~rst_ni) begin
        //la reset alarma este dezactivata
        gear_warning_o <= 1'b0;
    end else begin
        //parcurgem conditiile doar daca datele de la senzorii de zbor sunt valide
        if (flight_data_valid_i) begin
            //cond de risc, altitudine mica + viteza mica + trenul nu esre coborat
            if ((altitude_i < alt_thr_reg_i) && (speed_i < speed_thr_reg_i) && (fsm_state_i != ST_EXTENDED)) begin
                //pilotul poate opri alarma doar daca avionul este deasupra altitudinii critice
                if (mute_warn_i == 1'b1 && altitude_i >= CRITICAL_ALT)
                    gear_warning_o <= 1'b0; //alarma dezactivata (mute este activ)
                else
                    gear_warning_o <= 1'b1; //alarma activa pt siguranta
            end else begin 
                gear_warning_o <= 1'b0; //daca trenul este coborat sau parametrii revin la normal oprim alarma
            end
        end else begin
            gear_warning_o <= 1'b0; //daca datele de zbor nu sunt valide, alarma este dezactivata
        end
    end
end

endmodule