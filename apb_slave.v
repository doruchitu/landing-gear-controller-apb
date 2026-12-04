//interfata APB, face comunicatia intre procesorul principal si controller-ul trenului de aterizare
//cuprinde decodificarea adreselor, stocare registri de configurare, raporatre de stari

`timescale 1ns/1ps

module apb_slave (
    //interfata APB
    input               clk_i,
    input               rst_ni,
    input               psel_i,
    input               penable_i,
    input               pwrite_i,
    input [3:0]         paddr_i,
    input [15:0]        pwdata_i,

    output reg [15:0]   prdata_o,
    output              pready_o,
    output              pslverr_o,

    //semnal de stare de la avion
    input on_ground_i, //1 = avion pe sol, 0 = avio in aer

    //iesiri catre FSM
    output reg [15:0] ctl_reg_o, // TODO scrie in comentariu adresa fiecarui registru
    output reg [15:0] move_timeout_reg_o,
    output reg [15:0] alt_thr_reg_o,
    output reg [15:0] speed_thr_reg_o,

    //intrari de la FSM
    input [15:0] status_reg_i, //starea actuala a FSM
    input [15:0] gear_cycles_reg_i //nr total de cicluri complete
);

`include "landing_gear_params.vh" // de trecut valorile parametrilor si in documentatie

//assign pready_o = 1'b1;

always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
        pready_o <= 1'b0;
    end else begin
        if (psel_i && !penable_i) begin
            pready_o <= 1'b1; //transferul este gata
        end else begin
            pready_o <= 1'b0; //nu avem transfer activ
        end
    end
end

//transferul este activ (psel = 1, penable = 1)
wire ongoing_apb_transaction = psel_i ;

//cerere valida de scriere
wire is_write = ongoing_apb_transaction & pwrite_i;

//cond de erroare - accesraea unei adrese care nu exista
wire err_invalid_addr = (paddr_i > GEAR_CYCLES_ADDR);

//cond de erroare - scriere intr-un reg de tip RO
wire err_write_to_ro = is_write & ((paddr_i == STATUS_ADDR) | (paddr_i == GEAR_CYCLES_ADDR));

//cond de erroare - incearca reconfigurarea in timp ce avionul este in aer
wire err_write_in_air = is_write & ~on_ground_i;

always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
        pslverr_o <= 1'b0;
    end else begin
        if (psel_i && !penable_i) 
            pslverr_o <= err_invalid_addr | err_write_to_ro | err_write_in_air;
        else pslverr_o <= 1'b0; //nu avem transfer activ, deci nu avem eroare
    end
end

//scrierea in registri
always @(posedge clk_i or negedge rst_ni) begin // TODO cate un always pentru fiecare registru, sa nu mai fie un alw mare
    if (~rst_ni) begin
        //la activarea reset toti registrii iau valoarea default
        ctl_reg_o           <= CTL_RESET;
        move_timeout_reg_o  <= MOVE_TIMEOUT_RESET;
        alt_thr_reg_o       <= ALT_THR_RESET;
        speed_thr_reg_o     <= SPEED_THR_RESET;
    end else begin

        //auto resetare, acesti biti raman pe 1 doar un singur ciclu de ceas dupa scriere, apoi revin la 0 automat
        if (ctl_reg_o[14]) ctl_reg_o[14] <= 1'b0; //bit 14, clear fault, reset eroare FSM
        if (ctl_reg_o[11]) ctl_reg_o[11] <= 1'b0; //bit 11, clear cycle, resetare contor cicluri

        //scrierea are loc doar daca transferul este te tip write si nu avem erori
        if (is_write && ~pslverr_o) begin
            case (paddr_i)
                CTL_ADDR:           ctl_reg_o            <= pwdata_i;
                MOVE_TIMEOUT_ADDR:  move_timeout_reg_o   <= pwdata_i;
                ALT_THR_ADDR:       alt_thr_reg_o        <= pwdata_i;
                SPEED_THR_ADDR:     speed_thr_reg_o      <= pwdata_i;
                default: ; //nu avem actiuni pentru alte adrese
            endcase
        end
    end
end

//citirea din registri
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) 
    prdata_o = 16'h0000;
    else begin
    //daca perifericul este selectat si directia este de citire (pwrite = 0)
    if (psel_i && ~penable && ~pwrite_i) begin // numai in al doilea tact al tranzactiei actualizam PRDATA
        case (paddr_i)
            CTL_ADDR: prdata_o = ctl_reg_o;
            MOVE_TIMEOUT_ADDR: prdata_o = move_timeout_reg_o;
            ALT_THR_ADDR: prdata_o = alt_thr_reg_o;
            SPEED_THR_ADDR: prdata_o = speed_thr_reg_o;
            STATUS_ADDR: prdata_o = status_reg_i;
            GEAR_CYCLES_ADDR: prdata_o = gear_cycles_reg_i;
            default: prdata_o = 16'h0000; //adresa invalida si return 0
        endcase
    end
end

endmodule