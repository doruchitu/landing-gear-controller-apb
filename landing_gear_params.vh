// acest fisier contine parametrii globali ai proiectului

`ifndef LANDING_GEAR_PARAMS_VH
`define LANDING_GEAR_PARAMS_VH

// adresele APB pe 4 biti
localparam CTL_ADDR             = 4'h0; //control (enable, clear fault, mute)
localparam MOVE_TIMEOUT_ADDR    = 4'h1; //prag maxim de timp pentru manevra
localparam ALT_THR_ADDR         = 4'h2; //prag de altitudine pt activare alarma
localparam SPEED_THR_ADDR       = 4'h3; //prag de viteza pt activare alarma
localparam STATUS_ADDR          = 4'h4; //reg de stare (stare FSM, alarma, erori)
localparam GEAR_CYCLES_ADDR     = 4'h5; //contor pt nr total de cicluri complete

//val implicite pt reset
localparam CTL_RESET            = 16'h0000; //sistemul porneste dezactivat (enable = 0), avion la sol
localparam MOVE_TIMEOUT_RESET   = 16'h00C8; //200 in zecimal, timp maxim default de asteptare (200 cicli)
localparam ALT_THR_RESET        = 16'h03E8; //1000 in zecimal, altitudine default de avertizare (1000 feet)
localparam SPEED_THR_RESET      = 16'h00A0; //160 in zecimal, viteza implicita de avertizare (160 noduri, aprox 296 km/h)
localparam STATUS_RESET         = 16'h0000; //stare initiala (stare EXTINS, fara alarme active)
localparam GEAR_CYCLES_RESET    = 16'h0000; //contorul de cicluri porneste de la 0

//codificarea starilor FSM
localparam ST_EXTENDED      = 3'd0; //000 = EXTINS
localparam ST_RETREATING    = 3'd1; //001 = IN RETRAGERE
localparam ST_WITHDRAWN     = 3'd2; //010 = RETRAS
localparam ST_EXPANDING     = 3'd3; //011 = IN EXTINDERE
localparam ST_ERROR         = 3'd4; //100 = EROARE

`endif