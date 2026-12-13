`timescale 1ns/1ps

module landing_gear_fsm (
    //intrari si senzori de la avion
    input           clk_i,
    input           rst_ni,
    input           lever_down_i,        //comnda data de pilot, 1 = coborare tren, 0 = strangere tren
    input           on_ground_i,         //senzor sol, 1 = avion pe sol, 0 = avion in aer
    input [2:0]     wheel_up_locked_i,   //senzor blocare sus, avem 3 roti (stanga, dreapta, fata)
    input [2:0]     wheel_down_locked_i, //senzor blocare jos, tot 3 roti
    
    //intrari de config si control de la APB
    input [15:0]    ctl_reg_i,          // reg de control (enable, clear fault, clear cycle )
    input [15:0]    move_timeout_reg_i, //limita max de cicli de ceas pt o manevra
    input           warning_active_i,   //semnal de avertizare, 1 = alarma activa

    //iesiri catre sist hidraulic si cabina
    output reg          retract_valve_o, //valva hidraulica de retragere trenului de aterizare
    output reg          extend_valve_o,  //valva hidraulica de extindere a trenului de aterizare
    output reg          doors_open_o,    //deschidere trapa (usi) ale trenului de aterizare
    output reg          fault_o,         //defectiune 
    output reg [2:0]    green_light_o,   //3 leduri verzi, cate unul pt fiecare roata, 111 = toate rotile coborate
    output reg          red_light_o,     //ledul rosu zice ca trenul de aterizare este in miscare (adica face manevra de extindere/retragere) sau o eroare

    //iesiri catre reg RO din APB 
    output reg [15:0] status_reg_o     //reg status (stare FSM, eroare)
);

`include "landing_gear_params.vh"

reg [2:0] current_state, next_state; //starea curenta si starea viitoare
reg [15:0] current_timer; //cronometru de manevra

wire ctl_enable         = ctl_reg_i[15]; //bit 15, activare a controller-ului
wire ctl_clear_fault    = ctl_reg_i[14]; //bit 14, resetare a starii de eroare
wire ctl_clear_cycles   = ctl_reg_i[11]; //bit 11, resetare a contorului de cicluri

//actualizarea starii, a timer-ului si a contoarelor
always @(posedge clk_i or negedge rst_ni) begin
    if (~rst_ni) begin
        //la reset, sistemul porneste in starea de tren coborat cu toate contoarele pe 0
        current_state <= ST_EXTENDED;
        current_timer <= 16'd0;
        status_reg_o <= 16'd0;
    end else begin
        current_state <= next_state; 

        //numara ciclii doar in stari active de miscare (retragere/extindere)
        if (next_state == ST_RETREATING || next_state == ST_EXPANDING) begin
            if (current_state != next_state) current_timer <= 16'd0; //la intrarea in starea de miscare ia 0
            else current_timer <= current_timer + 1'b1; //incerementare la fiecare ciclu
        end else current_timer <= 16'd0; //reset in starile stationare

        //actualizare registru STATUS
        status_reg_o[15:13] <= next_state; //stare curenta FSM
        status_reg_o[12]    <= (next_state == ST_ERROR); //flag de eroare
        status_reg_o[6]     <= warning_active_i; //starea alarmei de altitudine/viteza
        status_reg_o[5]     <= on_ground_i; //starea senzorului de sol

        //cand apare o eroare, captureaza cauza
        if (next_state == ST_ERROR && current_state != ST_ERROR) begin
            if (current_state == ST_RETREATING) begin
                status_reg_o[11:10] <= 2'b01; //cod eroare 01, timeout la retragere
                status_reg_o[9:7] <= ~wheel_up_locked_i; //zice ce roata nu s-a blocat sus
            end else if (current_state == ST_EXPANDING) begin
                status_reg_o[11:10] <= 2'b10; //cod eroare 10, timeout la extindere
                status_reg_o[9:7] <= ~wheel_down_locked_i; //zice ce roata nu s-a blocat jos
            end
        end else if (next_state == ST_EXTENDED && current_state == ST_ERROR) begin
            //sterge codurile la revenirea din eroare
            status_reg_o[11:10] <= 2'b00;
            status_reg_o[9:7] <= 3'b000;
        end
    end
end

//starea urmatoare/viitoare
always @(*) begin
    //val default, se pastreaza starea curenta daca nu sunt indeplinite cond
    next_state = current_state;

    case (current_state)
        //starea 0, trenul este coborat si blocat la sol
        ST_EXTENDED: begin
            //retragerea incepe doar daca pilotul comanda sus (0), avionul esre in aer (0) sistemul este activ (1)
            if (lever_down_i == 1'b0 && on_ground_i == 1'b0 && ctl_enable == 1'b1)
                next_state = ST_RETREATING;
        end

        //starea 1, trenul este in curs de ridicare
        ST_RETREATING: begin
            if (wheel_up_locked_i == 3'b111)
                next_state = ST_WITHDRAWN; //toate cele 3 roti sunt blocate sus
            else if (current_timer >= move_timeout_reg_i)
                next_state = ST_ERROR; //eroare, a expirat timpul maxim pt manevra
        end 

        //starea 2, trenul este ridicat si blocat
        ST_WITHDRAWN: begin
            //extinderea incepe doar cand pilotul pune maneta in jos (1)
            if (lever_down_i == 1'b1)
                next_state = ST_EXPANDING;
        end

        //starea 3, tren in curs de coborare
        ST_EXPANDING: begin
            if (wheel_down_locked_i == 3'b111)
                next_state = ST_EXTENDED; //toate cele 3 roti sunt blocate jos
            else if (current_timer >= move_timeout_reg_i)
                next_state = ST_ERROR; //eroare, expirare timp max de manevra
        end

        //starea 4, eroare/defectiune
        ST_ERROR: begin
            //sistemul ramane blocta in siguranta pana la primirea comenzii de reset eroare de la APB
            if (ctl_clear_fault == 1'b1)
                next_state = ST_EXTENDED;
        end

        default: next_state = ST_EXTENDED;
    endcase
end

//iesirile
always @(*) begin
    retract_valve_o = 1'b0;
    extend_valve_o  = 1'b0;
    doors_open_o    = 1'b0;
    fault_o         = 1'b0;
    green_light_o   = 3'b000;
    red_light_o     = 1'b0;

    case (current_state)
        ST_EXTENDED:
            //trenul este blocat jos, se aprin luminile verzi
            green_light_o = 3'b111;

        ST_RETREATING: begin //in retragere
            doors_open_o    = 1'b1; //trapa deschisa
            retract_valve_o = 1'b1; //valva de ridicare activa
            red_light_o     = 1'b1; //indicator rosu activ
        end

        ST_WITHDRAWN: begin //tren blocat sus
           // TOTUL OPRIT 
        end

        ST_EXPANDING: begin //in extindere
            doors_open_o    = 1'b1; //trape deschise
            extend_valve_o  = 1'b1; //valva de coborare activa
            red_light_o     = 1'b1; //led rosu activ
        end

        ST_ERROR: begin //eroare
            fault_o     = 1'b1; // semnal de avarie activ
            red_light_o = 1'b1; // led rosu activ
            
            if (ctl_clear_fault) begin
                if(wheel_down_locked_i == 3'b111)
                    next_state = ST_EXTENDED; // trenul de aterizare este confirmat ca s-a blocat jos
                else if (wheel_up_locked_i == 3'b111)
                    next_state = ST_WITHDRAWN; // trenul de aterizare este confirmat ca s-a blocat sus
                else if (lever_down_i)
                    next_state = ST_EXPANDING; // trenul este neblocat jos si avionul este in aer si maneta este in jos => reia extinderea
                else 
                    next_state = ST_RETREATING; // trenul este neblocat sus si avionul este in aer si maneta este sus => reia retragerea 
            end else
                next_state = ST_ERROR;
        end
    endcase
end


endmodule