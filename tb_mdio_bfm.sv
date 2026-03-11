// Self-checking testbench for MDIO Master & Slave BFMs
// Tests Clause 22 and Clause 45 read/write operations

`timescale 1ns / 1ps

module tb_mdio_bfm;

    // =====================================================================
    //  Signals
    // =====================================================================

    wire        mdc;
    wire        master_o, master_oe;
    wire        slave_o,  slave_oe;
    wire        master_i, slave_i;

    // Shared open-drain bus: whoever asserts OE drives, else pull-up to 1
    wire mdio_bus;
    assign mdio_bus = master_oe ? master_o : (slave_oe ? slave_o : 1'b1);

    // Cross-connect
    assign master_i = mdio_bus;
    assign slave_i  = mdio_bus;

    // =====================================================================
    //  DUT Instantiation
    // =====================================================================

    mdio_master_bfm #(
        .MDC_HALF_PERIOD(20)
    ) u_master (
        .mdc    (mdc),
        .mdio_o (master_o),
        .mdio_oe(master_oe),
        .mdio_i (master_i)
    );

    mdio_slave_bfm #(
        .PHY_ADDR(5'd1)
    ) u_slave (
        .mdc    (mdc),
        .mdio_i (slave_i),
        .mdio_o (slave_o),
        .mdio_oe(slave_oe)
    );

    // =====================================================================
    //  Test Infrastructure
    // =====================================================================

    int pass_count;
    int fail_count;

    task check(input string name, input [15:0] expected, input [15:0] actual);
        if (actual === expected) begin
            $display("[PASS] %s: expected=0x%04X, got=0x%04X", name, expected, actual);
            pass_count++;
        end else begin
            $display("[FAIL] %s: expected=0x%04X, got=0x%04X", name, expected, actual);
            fail_count++;
        end
    endtask

    // =====================================================================
    //  Test Sequence
    // =====================================================================

    logic [15:0] rd_data;
    logic [15:0] reg_val;

    initial begin
        pass_count = 0;
        fail_count = 0;

        $display("========================================");
        $display("  MDIO BFM Testbench");
        $display("========================================");

        // Allow slave responder to start
        #100;

        // ─────────────────────────────────────────────────────────────
        // Test 1: C45 Write then Read
        // ─────────────────────────────────────────────────────────────
        $display("\n--- Test 1: C45 Write then Read ---");
        u_master.c45_write(5'd1, 5'd3, 16'h0010, 16'hCAFE);
        #200;
        u_master.c45_read(5'd1, 5'd3, 16'h0010, rd_data);
        check("C45 write/read 0xCAFE", 16'hCAFE, rd_data);

        // Verify via slave API
        u_slave.get_reg(5'd3, 16'h0010, reg_val);
        check("C45 slave reg check", 16'hCAFE, reg_val);

        #200;

        // ─────────────────────────────────────────────────────────────
        // Test 2: C22 Write then Read
        // ─────────────────────────────────────────────────────────────
        $display("\n--- Test 2: C22 Write then Read ---");
        u_master.c22_write(5'd1, 5'd0, 16'hBEEF);
        #200;
        u_master.c22_read(5'd1, 5'd0, rd_data);
        check("C22 write/read 0xBEEF", 16'hBEEF, rd_data);

        // Verify via slave API
        u_slave.get_reg_c22(5'd0, reg_val);
        check("C22 slave reg check", 16'hBEEF, reg_val);

        #200;

        // ─────────────────────────────────────────────────────────────
        // Test 3: Multiple C45 registers
        // ─────────────────────────────────────────────────────────────
        $display("\n--- Test 3: Multiple C45 Registers ---");

        u_master.c45_write(5'd1, 5'd1, 16'h0000, 16'h1111);
        #200;
        u_master.c45_write(5'd1, 5'd1, 16'h0001, 16'h2222);
        #200;
        u_master.c45_write(5'd1, 5'd2, 16'h0000, 16'h3333);
        #200;

        u_master.c45_read(5'd1, 5'd1, 16'h0000, rd_data);
        check("C45 dev1/reg0 = 0x1111", 16'h1111, rd_data);
        #200;

        u_master.c45_read(5'd1, 5'd1, 16'h0001, rd_data);
        check("C45 dev1/reg1 = 0x2222", 16'h2222, rd_data);
        #200;

        u_master.c45_read(5'd1, 5'd2, 16'h0000, rd_data);
        check("C45 dev2/reg0 = 0x3333", 16'h3333, rd_data);
        #200;

        // ─────────────────────────────────────────────────────────────
        // Test 4: Multiple C22 registers
        // ─────────────────────────────────────────────────────────────
        $display("\n--- Test 4: Multiple C22 Registers ---");

        u_master.c22_write(5'd1, 5'd1, 16'hAAAA);
        #200;
        u_master.c22_write(5'd1, 5'd2, 16'hBBBB);
        #200;

        u_master.c22_read(5'd1, 5'd1, rd_data);
        check("C22 reg1 = 0xAAAA", 16'hAAAA, rd_data);
        #200;

        u_master.c22_read(5'd1, 5'd2, rd_data);
        check("C22 reg2 = 0xBBBB", 16'hBBBB, rd_data);
        #200;

        // ─────────────────────────────────────────────────────────────
        // Test 5: Address mismatch — slave must not respond
        // ─────────────────────────────────────────────────────────────
        $display("\n--- Test 5: Address Mismatch ---");

        // Pre-load slave C22 reg 5 with known value
        u_slave.set_reg_c22(5'd5, 16'h5555);

        // Write to wrong PRTAD (PHY_ADDR=1, we send to 2)
        u_master.c22_write(5'd2, 5'd5, 16'hDEAD);
        #200;

        // Slave reg 5 should still be 0x5555 (not overwritten)
        u_slave.get_reg_c22(5'd5, reg_val);
        check("Addr mismatch: reg unchanged", 16'h5555, reg_val);

        // Read from wrong PRTAD — slave should not drive, bus stays high → 0xFFFF
        u_master.c22_read(5'd2, 5'd5, rd_data);
        check("Addr mismatch: read returns 0xFFFF", 16'hFFFF, rd_data);

        #200;

        // ─────────────────────────────────────────────────────────────
        // Test 6: C45 address mismatch
        // ─────────────────────────────────────────────────────────────
        $display("\n--- Test 6: C45 Address Mismatch ---");

        u_slave.set_reg(5'd7, 16'h0042, 16'h7777);

        u_master.c45_write(5'd3, 5'd7, 16'h0042, 16'hBAD0);
        #200;

        u_slave.get_reg(5'd7, 16'h0042, reg_val);
        check("C45 addr mismatch: reg unchanged", 16'h7777, reg_val);

        #200;

        // ─────────────────────────────────────────────────────────────
        // Summary
        // ─────────────────────────────────────────────────────────────
        $display("\n========================================");
        $display("  Results: %0d PASSED, %0d FAILED", pass_count, fail_count);
        $display("========================================");

        if (fail_count == 0)
            $display("TEST PASSED");
        else
            $display("TEST FAILED");

        $finish;
    end

endmodule
