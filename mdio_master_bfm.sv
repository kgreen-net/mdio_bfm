// MDIO Master BFM — task-based driver for Clause 22 and Clause 45 frames
// Drives discrete signals: mdc, mdio_o, mdio_oe; samples mdio_i
// Protocol: drive data on MDC falling edge, sample on MDC rising edge

`timescale 1ns / 1ps

module mdio_master_bfm #(
    parameter int MDC_HALF_PERIOD = 20  // MDC half-period in timeunits (20 ns → 25 MHz)
) (
    output logic mdc,
    output logic mdio_o,
    output logic mdio_oe,
    input  logic mdio_i
);

    // =====================================================================
    //  Initialisation
    // =====================================================================
    initial begin
        mdc     = 1'b0;
        mdio_o  = 1'b1;
        mdio_oe = 1'b0;
    end

    // =====================================================================
    //  Internal helpers
    // =====================================================================

    // Drive preamble — 32 ones; OE and data set at falling edge
    task send_preamble();
        int i;
        for (i = 0; i < 32; i++) begin
            #MDC_HALF_PERIOD;
            mdc     = 1'b0;
            mdio_oe = 1'b1;
            mdio_o  = 1'b1;
            #MDC_HALF_PERIOD;
            mdc = 1'b1;
        end
    endtask

    // Shift out `count` MSBs of `data`; OE and data set at falling edge
    task send_bits(input logic [31:0] data, input int count);
        int i;
        logic [31:0] sr;
        sr = data;
        for (i = 0; i < count; i++) begin
            #MDC_HALF_PERIOD;
            mdc     = 1'b0;
            mdio_oe = 1'b1;
            mdio_o  = sr[31];
            sr      = {sr[30:0], 1'b0};
            #MDC_HALF_PERIOD;
            mdc = 1'b1;
        end
    endtask

    // Sample `count` bits on rising edges, MSB first
    // OE released at falling edge to avoid race with previous posedge
    task recv_bits(output logic [15:0] data, input int count);
        int i;
        data = '0;
        for (i = 0; i < count; i++) begin
            #MDC_HALF_PERIOD;
            mdc     = 1'b0;
            mdio_oe = 1'b0;
            mdio_o  = 1'b1;
            #MDC_HALF_PERIOD;
            mdc = 1'b1;
            data = {data[14:0], mdio_i};
        end
    endtask

    // Master-driven TA for writes: drive 1 then 0
    task drive_ta();
        // TA bit 1
        #MDC_HALF_PERIOD;
        mdc     = 1'b0;
        mdio_oe = 1'b1;
        mdio_o  = 1'b1;
        #MDC_HALF_PERIOD;
        mdc = 1'b1;
        // TA bit 0
        #MDC_HALF_PERIOD;
        mdc    = 1'b0;
        mdio_o = 1'b0;
        #MDC_HALF_PERIOD;
        mdc = 1'b1;
    endtask

    // Release bus for read TA: let PHY drive, sample TA bits on rising edges
    // OE released at falling edge
    task release_ta(output logic ta_err);
        logic ta_bit;
        ta_err = 1'b0;
        // First TA bit
        #MDC_HALF_PERIOD;
        mdc     = 1'b0;
        mdio_oe = 1'b0;
        mdio_o  = 1'b1;
        #MDC_HALF_PERIOD;
        mdc = 1'b1;
        // Second TA bit — PHY must drive 0
        #MDC_HALF_PERIOD;
        mdc = 1'b0;
        #MDC_HALF_PERIOD;
        mdc = 1'b1;
        ta_bit = mdio_i;
        if (ta_bit !== 1'b0)
            ta_err = 1'b1;
    endtask

    // Return MDC to idle (low), release bus — changes at falling edge
    task idle_bus();
        #MDC_HALF_PERIOD;
        mdc     = 1'b0;
        mdio_oe = 1'b0;
        mdio_o  = 1'b1;
    endtask

    // =====================================================================
    //  Clause 22 Tasks
    // =====================================================================

    task c22_write(input [4:0] phyad, input [4:0] regad, input [15:0] data);
        logic [31:0] header;
        send_preamble();
        header = {2'b01, 2'b01, phyad, regad, 18'd0};
        send_bits(header, 14);
        drive_ta();
        send_bits({data, 16'd0}, 16);
        idle_bus();
    endtask

    task c22_read(input [4:0] phyad, input [4:0] regad, output [15:0] data);
        logic [31:0] header;
        logic ta_err;
        send_preamble();
        header = {2'b01, 2'b10, phyad, regad, 18'd0};
        send_bits(header, 14);
        release_ta(ta_err);
        if (ta_err)
            $warning("[mdio_master_bfm] C22 read TA error (PHY did not drive 0)");
        recv_bits(data, 16);
        idle_bus();
    endtask

    // =====================================================================
    //  Clause 45 Tasks
    // =====================================================================

    task c45_addr_frame(input [4:0] prtad, input [4:0] devad, input [15:0] reg_addr);
        logic [31:0] header;
        send_preamble();
        header = {2'b00, 2'b00, prtad, devad, 18'd0};
        send_bits(header, 14);
        drive_ta();
        send_bits({reg_addr, 16'd0}, 16);
        idle_bus();
    endtask

    task c45_write(input [4:0] prtad, input [4:0] devad,
                   input [15:0] reg_addr, input [15:0] data);
        logic [31:0] header;
        c45_addr_frame(prtad, devad, reg_addr);
        send_preamble();
        header = {2'b00, 2'b01, prtad, devad, 18'd0};
        send_bits(header, 14);
        drive_ta();
        send_bits({data, 16'd0}, 16);
        idle_bus();
    endtask

    task c45_read(input [4:0] prtad, input [4:0] devad,
                  input [15:0] reg_addr, output [15:0] data);
        logic [31:0] header;
        logic ta_err;
        c45_addr_frame(prtad, devad, reg_addr);
        send_preamble();
        header = {2'b00, 2'b11, prtad, devad, 18'd0};
        send_bits(header, 14);
        release_ta(ta_err);
        if (ta_err)
            $warning("[mdio_master_bfm] C45 read TA error (PHY did not drive 0)");
        recv_bits(data, 16);
        idle_bus();
    endtask

endmodule
