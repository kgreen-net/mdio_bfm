// MDIO Slave BFM — PHY responder with register file
// Supports Clause 22 and Clause 45, keyed by PHY_ADDR parameter
// Samples mdio_i on MDC rising edges, drives mdio_o on MDC falling edges

`timescale 1ns / 1ps

module mdio_slave_bfm #(
    parameter logic [4:0] PHY_ADDR = 5'd1
) (
    input  logic mdc,
    input  logic mdio_i,
    output logic mdio_o,
    output logic mdio_oe
);

    // =====================================================================
    //  Register Storage
    // =====================================================================

    // C45: keyed by {devad[4:0], reg_addr[15:0]} = 21-bit key
    logic [15:0] regfile [int];

    // C22: keyed by regad[4:0]
    logic [15:0] regfile_c22 [int];

    // Latched C45 address frame fields
    logic [4:0]  latched_devad;
    logic [15:0] latched_reg_addr;

    // Transaction counters (public)
    int txn_count;

    // =====================================================================
    //  Initialisation
    // =====================================================================

    initial begin
        mdio_o    = 1'b1;
        mdio_oe   = 1'b0;
        txn_count = 0;
        latched_devad    = '0;
        latched_reg_addr = '0;
    end

    // =====================================================================
    //  Public API Tasks
    // =====================================================================

    function int make_c45_key(input [4:0] dv, input [15:0] ad);
        return {11'b0, dv, ad};
    endfunction

    task set_reg(input [4:0] devad, input [15:0] addr, input [15:0] data);
        regfile[make_c45_key(devad, addr)] = data;
    endtask

    task get_reg(input [4:0] devad, input [15:0] addr, output [15:0] data);
        int key;
        key = make_c45_key(devad, addr);
        if (regfile.exists(key) != 0)
            data = regfile[key];
        else
            data = 16'hFFFF;  // default for uninitialized
    endtask

    task set_reg_c22(input [4:0] regad, input [15:0] data);
        regfile_c22[int'(regad)] = data;
    endtask

    task get_reg_c22(input [4:0] regad, output [15:0] data);
        if (regfile_c22.exists(int'(regad)) != 0)
            data = regfile_c22[int'(regad)];
        else
            data = 16'hFFFF;
    endtask

    // =====================================================================
    //  Automatic Responder
    // =====================================================================

    // Sample a single bit on the next rising edge of MDC
    task automatic sample_bit(output logic b);
        @(posedge mdc);
        b = mdio_i;
    endtask

    // Drive a single bit: set data before falling edge, hold through rising edge
    task automatic drive_bit(input logic b);
        @(negedge mdc);
        mdio_o  = b;
        mdio_oe = 1'b1;
    endtask

    initial begin
        logic       bit_val;
        logic [1:0] st_field;
        logic [1:0] op_field;
        logic [4:0] phyad;
        logic [4:0] devad;
        logic [4:0] regad;
        logic [15:0] data_field;
        logic [15:0] addr_field;
        int          i;
        int          key;
        logic        addr_match;

        forever begin
            // ── Wait for preamble (32 consecutive ones) ─────────────
            begin : detect_preamble
                int ones_count;
                ones_count = 0;
                while (ones_count < 32) begin
                    sample_bit(bit_val);
                    if (bit_val === 1'b1)
                        ones_count++;
                    else
                        ones_count = 0;
                end
            end

            // ── ST field (2 bits) ───────────────────────────────────
            sample_bit(st_field[1]);
            sample_bit(st_field[0]);

            // ── OP field (2 bits) ───────────────────────────────────
            sample_bit(op_field[1]);
            sample_bit(op_field[0]);

            // ── PHYAD / PRTAD (5 bits) ─────────────────────────────
            for (i = 4; i >= 0; i--)
                sample_bit(phyad[i]);

            // ── DEVAD / REGAD (5 bits) ──────────────────────────────
            for (i = 4; i >= 0; i--)
                sample_bit(devad[i]);

            addr_match = (phyad == PHY_ADDR);

            // Determine clause type from ST field
            if (st_field == 2'b01) begin : clause22_frame
                // ══════════════════════════════════════════════════════
                // Clause 22 — regad is in the devad field position
                // ══════════════════════════════════════════════════════
                regad = devad;

                if (op_field == 2'b01) begin : c22_write
                    // ── TA (2 bits, master-driven) — just consume ────
                    sample_bit(bit_val);
                    sample_bit(bit_val);
                    // ── Data (16 bits) ──────────────────────────────
                    for (i = 15; i >= 0; i--)
                        sample_bit(data_field[i]);
                    if (addr_match) begin
                        regfile_c22[int'(regad)] = data_field;
                        txn_count++;
                    end
                end else if (op_field == 2'b10) begin : c22_read
                    if (addr_match) begin
                        // ── TA: drive 0 for both TA bits ────────────
                        drive_bit(1'b0);
                        drive_bit(1'b0);
                        // ── Data: drive 16 bits from regfile ────────
                        if (regfile_c22.exists(int'(regad)) != 0)
                            data_field = regfile_c22[int'(regad)];
                        else
                            data_field = 16'hFFFF;
                        for (i = 15; i >= 0; i--)
                            drive_bit(data_field[i]);
                        // Release bus after data
                        @(negedge mdc);
                        mdio_oe = 1'b0;
                        mdio_o  = 1'b1;
                        txn_count++;
                    end else begin
                        // Address mismatch — consume remaining bits
                        for (i = 0; i < 18; i++)
                            sample_bit(bit_val);
                    end
                end else begin
                    // Unknown C22 OP — consume remaining frame
                    for (i = 0; i < 18; i++)
                        sample_bit(bit_val);
                end

            end else if (st_field == 2'b00) begin : clause45_frame
                // ══════════════════════════════════════════════════════
                // Clause 45
                // ══════════════════════════════════════════════════════

                if (op_field == 2'b00) begin : c45_address
                    // ── TA (2 bits, master-driven) — just consume ────
                    sample_bit(bit_val);
                    sample_bit(bit_val);
                    // ── Register address (16 bits) ───────────────────
                    for (i = 15; i >= 0; i--)
                        sample_bit(addr_field[i]);
                    if (addr_match) begin
                        latched_devad    = devad;
                        latched_reg_addr = addr_field;
                        txn_count++;
                    end

                end else if (op_field == 2'b01) begin : c45_write
                    // ── TA (2 bits, master-driven) — just consume ────
                    sample_bit(bit_val);
                    sample_bit(bit_val);
                    // ── Data (16 bits) ──────────────────────────────
                    for (i = 15; i >= 0; i--)
                        sample_bit(data_field[i]);
                    if (addr_match) begin
                        key = make_c45_key(latched_devad, latched_reg_addr);
                        regfile[key] = data_field;
                        txn_count++;
                    end

                end else if (op_field == 2'b11) begin : c45_read
                    if (addr_match) begin
                        // ── TA: drive 0 for both TA bits ────────────
                        drive_bit(1'b0);
                        drive_bit(1'b0);
                        // ── Data: drive 16 bits from regfile ────────
                        key = make_c45_key(latched_devad, latched_reg_addr);
                        if (regfile.exists(key) != 0)
                            data_field = regfile[key];
                        else
                            data_field = 16'hFFFF;
                        for (i = 15; i >= 0; i--)
                            drive_bit(data_field[i]);
                        // Release bus after data
                        @(negedge mdc);
                        mdio_oe = 1'b0;
                        mdio_o  = 1'b1;
                        txn_count++;
                    end else begin
                        // Address mismatch — consume remaining bits
                        for (i = 0; i < 18; i++)
                            sample_bit(bit_val);
                    end

                end else begin
                    // Unknown C45 OP — consume remaining frame
                    for (i = 0; i < 18; i++)
                        sample_bit(bit_val);
                end

            end else begin
                // Unknown ST field — skip, loop back to preamble detection
            end

        end // forever
    end

endmodule
