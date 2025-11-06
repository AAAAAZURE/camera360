// Standalone top for HC-05 Bluetooth controlled 270° positional servo
// Pins: STATE=C19, RXD=D19, TXD=C20, EN=F19, SERVO=A16
// Baud: 9600, Commands (ASCII terminated by \n or \r):
//  - A0..270     : set absolute angle in degrees (0..270)
//  - P500..2500  : set pulse width directly in microseconds (optional)
//  - L           : angle=0°
//  - R           : angle=max (270°)
//  - X           : angle=mid (135°)
module bt_servo_top (
    input  wire clk,
    input  wire rst_n,
    input  wire bt_state,
    input  wire bt_rxd,
    output wire bt_txd,
    output wire bt_en,
    output wire servo_pwm
);
    assign bt_en = 1'b0; // normal mode (AT disabled)

    // UART 9600
    wire       rx_valid;
    wire [7:0] rx_data;
    uart_rx #(.CLK_FREQ(50_000_000), .BAUD(9600)) u_rx (
        .clk(clk), .rst_n(rst_n), .rxd(bt_rxd), .rx_valid(rx_valid), .rx_data(rx_data)
    );

    // Optional TX: echo 'OK' after command
    reg        tx_start;
    wire       tx_busy;
    reg  [7:0] tx_byte;
    uart_tx #(.CLK_FREQ(50_000_000), .BAUD(9600)) u_tx (
        .clk(clk), .rst_n(rst_n), .tx_data(tx_byte), .tx_start(tx_start), .tx_busy(tx_busy), .txd(bt_txd)
    );

    // Command parser
    reg [15:0] pulse_us;
    reg [1:0]  mode; // 0 idle, 1 reading P, 2 reserved, 3 reading A
    reg [15:0] num_accum;
    reg [15:0] min_us;
    reg [15:0] max_us;

    // default neutral
    initial begin
        pulse_us = 16'd1500; // mid
        mode     = 2'd0;
        num_accum= 16'd0;
        // default endpoints for 270° servo (safe wide range)
        min_us   = 16'd500;
        max_us   = 16'd2500;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pulse_us <= 16'd1500;
            mode     <= 2'd0;
            num_accum<= 16'd0;
            tx_start <= 1'b0;
            tx_byte  <= 8'd0;
        end else begin
            tx_start <= 1'b0;
            if (rx_valid) begin
                case (rx_data)
                    "P": begin mode <= 2'd1; num_accum <= 16'd0; end
                    "A": begin mode <= 2'd3; num_accum <= 16'd0; end
                    "L": begin // 0°
                        pulse_us <= min_us;
                        mode <= 2'd0; tx_byte<="O"; tx_start<=1'b1;
                    end
                    "R": begin // 270°
                        pulse_us <= max_us;
                        mode <= 2'd0; tx_byte<="O"; tx_start<=1'b1;
                    end
                    "X": begin // 135° (mid)
                        pulse_us <= min_us + ((16'd135 * (max_us-min_us)) / 16'd270);
                        mode <= 2'd0; tx_byte<="O"; tx_start<=1'b1;
                    end
                    "\n","\r": begin
                        if (mode == 2'd1) begin
                            // apply microseconds
                            if (num_accum < 16'd500)      pulse_us <= 16'd500;
                            else if (num_accum > 16'd2500) pulse_us <= 16'd2500;
                            else                            pulse_us <= num_accum;
                        end else if (mode == 2'd3) begin
                            // angle mapping A0..270 -> min_us..max_us
                            // Simplified calculation avoiding division:
                            // For 270° servo: 0° -> 500us, 135° -> 1500us, 270° -> 2500us
                            // Linear approximation: pulse_us ≈ 500 + (angle * 2000) / 270
                            // Use shift: angle * 7.4 ≈ (angle * 7) + (angle >> 2)
                            if (num_accum > 16'd270) begin
                                pulse_us <= max_us;
                            end else begin
                                pulse_us <= min_us + ((num_accum << 3) - num_accum) + (num_accum >> 2);  // ≈ angle * 7.25
                            end
                        end
                        mode <= 2'd0;
                        tx_byte  <= "K"; tx_start <= 1'b1;
                    end
                    default: begin
                        if (mode != 2'd0) begin
                            if (rx_data >= "0" && rx_data <= "9") begin
                                num_accum <= num_accum*10 + (rx_data-"0");
                            end
                        end
                    end
                endcase
            end
        end
    end

    // Servo PWM
    servo_pwm #(.CLK_FREQ(50_000_000)) u_servo (
        .clk(clk), .rst_n(rst_n), .pulse_us(pulse_us), .pwm_out(servo_pwm)
    );
endmodule