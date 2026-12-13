`timescale 1ns/1ps

module tb_landing_gear;

    reg clk_i;
    reg rst_ni;

    reg         psel_i;
    reg         penable_i;
    reg         pwrite_i;
    reg [3:0]   paddr_i;
    reg [15:0]  pwdata_i;
    wire [15:0] prdata_o;
    wire        pready_o;
    wire        pslverr_o;

    reg         flight_data_valid_i;
    reg [15:0]  altitude_i;
    reg [15:0]  speed_i;

    reg         lever_down_i;
    reg         on_ground_i;
    reg [2:0]   wheel_up_locked_i;
    reg [2:0]   wheel_down_locked_i;

    wire        retract_valve_o;
    wire        extend_valve_o;
    wire        doors_open_o;
    wire        fault_o;
    wire [2:0]  green_light_o;
    wire        red_light_o;
    wire        gear_warning_o;

    //instantierea modulului testat
    landing_gear_top dut (
        .clk_i               (clk_i),
        .rst_ni              (rst_ni),
        .psel_i              (psel_i),
        .penable_i           (penable_i),
        .pwrite_i            (pwrite_i),
        .paddr_i             (paddr_i),
        .pwdata_i            (pwdata_i),
        .prdata_o            (prdata_o),
        .pready_o            (pready_o),
        .pslverr_o           (pslverr_o),
        .flight_data_valid_i (flight_data_valid_i),
        .altitude_i          (altitude_i),
        .speed_i             (speed_i),
        .lever_down_i        (lever_down_i),
        .on_ground_i         (on_ground_i),
        .wheel_up_locked_i   (wheel_up_locked_i),
        .wheel_down_locked_i (wheel_down_locked_i),
        .retract_valve_o     (retract_valve_o),
        .extend_valve_o      (extend_valve_o),
        .doors_open_o        (doors_open_o),
        .fault_o             (fault_o),
        .green_light_o       (green_light_o),
        .red_light_o         (red_light_o),
        .gear_warning_o      (gear_warning_o)
    );

    //generator de ceas, perioada T = 10ns, frecv 100 MHz
    initial begin
        clk_i = 0;
        forever #5 clk_i = ~clk_i;
    end

    //efectuarea unei scrieri pe magistrala APB
    task apb_write(input [3:0] addr, input [15:0] data);
        begin
            //faza 1, setup phase, psel = 1, penable = 0
            @(posedge clk_i);
            psel_i <= 1;
            pwrite_i <= 1;
            paddr_i <= addr;
            pwdata_i <= data;
            penable_i <= 0;

            //faza 2, acces phase, penable devine 1
            @(posedge clk_i);
            penable_i <= 1;

            //finalizeaza transfer si elibereaza magistrala
            @(posedge clk_i);
            psel_i <= 0;
            penable_i <= 0;
            pwrite_i <= 0;
        end     
    endtask

    initial begin
        //pas 1, initializare si reset (avionul este pe pista)
        rst_ni              = 0; //activare reset asincron
        psel_i              = 0;
        penable_i           = 0;
        pwrite_i            = 0;
        paddr_i             = 0;
        pwdata_i            = 0;
        flight_data_valid_i = 1; //senzorii de zbor trimit date valide
        altitude_i          = 16'd5000; //altitudine sigura (5000 feet)
        speed_i             = 16'd250; //viteza sigura (250noduri)
        lever_down_i        = 1; //maneta zice ca trenul este jos
        on_ground_i         = 1; //avionul este pe sol
        wheel_up_locked_i   = 3'b000; //rotile nu sunt blocate sus
        wheel_down_locked_i = 3'b111; //rotile sunt blocate jos

        #20
        rst_ni = 1; //eliberare reset si FSM trece in starea ST_EXTENDED
        #20;

        //pas 2, activez controller prin APB
        apb_write(4'h0, 16'h8000); //scrie 16'h8000(bitul 15 = 1) in reg CTL (adresa 0) pt enable
        #20;

        //pas 3, decolare avion si retragere tren
        on_ground_i = 0; //avionul nu mai e pe pista
        #20;

        lever_down_i = 0; //pilotul ridica maneta, asta inseamna ca FSM trece in starea ST_RETREATING
        #20;

        wheel_down_locked_i = 3'b000; //rotile se deblocheaza de jos si ajung sus
        #100;

        wheel_up_locked_i = 3'b111; //rotile sunt blocate sus si FSM trece in starea ST_WITHDRAWN
        #50;

        //pas 4, sist de avertizare test
        altitude_i = 16'd800; //setat altitudine sub altitudinea implicita care este 1000
        speed_i = 16'd140; //setat viteza sub viteza implicita care este 160
        #50 //acum warning_gear_o ar trebuie sa fie 1 pentru ca trenule este sus

        //pas 5, test functie Mute
       apb_write(4'h0, 16'ha000); //scriu 16'hA000(bitul 15 = enable, bitul 13 = mute) asta inseamna ca gear_warning_o trebuie sa devina 0
       #50;

       altitude_i = 16'd150;      // sub CRITICAL_ALT (200 ft) -> gear_warning_o revine pe 1!
       #50;

        //pas 6, simulam defectiunea
       lever_down_i = 1; //pilotul activeaza coborarea trenului, FSM trece in starea ST_EXPANDING
       wheel_up_locked_i = 3'b000; //rotile incep sa coboare dar nu activez wheel_down_locked_i
       #2200; //asteptam 2200 ns (adica 220 de cicli, pragul default este de 200 cicli deci FSM intra in starea ST_ERROR)

        //pas 7, revenire din starea de eroare (clear fault)
        // 1. Resetam eroarea cat timp rotile sunt inca neblocate (in aer, maneta jos)
        // -> FSM-ul trece din ST_ERROR (100) in ST_EXPANDING (011), fault_o cade in 0, red_light_o ramane 1
       apb_write(4'h0, 16'hc000); //scriu 16'hC000(adica bitul 15 = enable, bitul 14 = clear fault)
       #40;

        // 2. Senzorii confirma blocarea rotilor jos
        // -> FSM-ul trece din ST_EXPANDING (011) in ST_EXTENDED (000), red_light_o = 0, green_light_o = 111
       wheel_down_locked_i = 3'b111;
       #40;
       $finish; 
    end

    initial begin
        $monitor("T = %0t | ground = %b | valves: retract = %b extend = %b | fault = %b | rdata = %h",
                $time, on_ground_i, lever_down_i, retract_valve_o, extend_valve_o, fault_o, gear_warning_o, prdata_o);
    end

endmodule