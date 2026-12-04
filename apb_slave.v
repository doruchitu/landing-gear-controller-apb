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
    output reg [15:0] ctl_reg_o, // adresa 0x0 - reg de control RW
    output reg [15:0] move_timeout_reg_o, //adresa 0x1 - timp max de manevra RW
    output reg [15:0] alt_thr_reg_o, //adresa 0x2 - prag altitudine RW
    output reg [15:0] speed_thr_reg_o, //adresa 0x3 - prag viteza RW

    //intrari de la FSM
    input [15:0] status_reg_i, //adresa 0x4 - starea actuala a FSM
    input [15:0] gear_cycles_reg_i //adresa 0x5 - nr total de cicluri complete
);

`include "landing_gear_params.vh" 

//semnal pready_o activ in faza de acces a transferului APB
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
        pready_o <= 1'b0;
    end else begin
        if (psel_i && !penable_i) begin
            pready_o <= 1'b1; //transferul va fi gata in ciclul urmator de ceas
        end else begin
            pready_o <= 1'b0; //nu avem transfer activ
        end
    end
end

//transferul este activ 
wire ongoing_apb_transaction = psel_i ;

//cerere valida de scriere
wire is_write = ongoing_apb_transaction & pwrite_i;

//cond de erroare - accesraea unei adrese care nu exista
wire err_invalid_addr = (paddr_i > GEAR_CYCLES_ADDR);

//cond de erroare - scriere intr-un reg de tip RO
wire err_write_to_ro = is_write & ((paddr_i == STATUS_ADDR) | (paddr_i == GEAR_CYCLES_ADDR));

//cond de erroare - incearca reconfigurarea in timp ce avionul este in aer
wire err_write_in_air = is_write & ~on_ground_i;

//semnal pt o scriere valida (in faza de acces fara erori)
wire valid_write = psel_i && penable_i && pwrite_i && ~plverr_o;

//generare semnal de eroare pslverr_o
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
        pslverr_o <= 1'b0;
    end else begin
        if (psel_i && ~penable_i) 
            pslverr_o <= err_invalid_addr | err_write_to_ro | err_write_in_air;
        else 
            pslverr_o <= 1'b0; //nu avem transfer activ, deci nu avem eroare
    end
end

//scrierea in registri
//reg CTL (adresa 0x0)
always @(posedge clk_i or negedge rst_ni) begin
    if(~rst_ni)
        ctl_reg_o <= CTL_RESET;
    else begin
        //auto-reset, acesti biti raman pe 1 doar un ciclu de ceas dupa scriere
        if (ctl_reg_o[14]) ctl_reg_o[14] <= 1'b0; // bit 14: clear_fault
        if (ctl_reg_o[11]) ctl_reg_o[11] <= 1'b0; // bit 11: clear_cycles

        //scriere noua prin APB
        if (valid_write && (paddr_i == CTL_ADDR))
            ctl_reg_o <= pwdata_i;
    end
end

//reg MOVE_TIMEOUT (adresa 0x1)
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni)
        move_timeout_reg_o <= MOVE_TIMEOUT_RESET;
    else if (valid_write && (paddr_i == MOVE_TIMEOUT_ADDR))
        move_timeout_reg_o <= pwdata_i;
end

//reg ALT_THR (adresa 0x2)
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni)
        alt_thr_reg_o <= ALT_THR_RESET;
    else if (valid_write && (paddr_i == ALT_THR_ADDR))
        alt_thr_reg_o <= pwdata_i;
end

//reg SPEED_THR (adresa 0x3)
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni)
        speed_thr_reg_o <= SPEED_THR_RESET;
    else if (valid_write && (paddr_i == SPEED_THR_ADDR))
        speed_thr_reg_o <= pwdata_i;
end

//citirea din registri
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) 
        prdata_o <= 16'h0000;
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
end

endmodule