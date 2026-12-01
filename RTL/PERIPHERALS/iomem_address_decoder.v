`timescale 1ns / 1ps

module iomem_address_decoder (
    input  wire        clk,
    input  wire        resetn,
    
    // Native PicoSoC Bus
    input  wire        iomem_valid,
    input  wire        iomem_instr,
    input  wire [31:0] iomem_addr,
    input  wire [31:0] iomem_wdata,
    input  wire [ 3:0] iomem_wstrb,
    
    output reg         iomem_ready,
    output reg  [31:0] iomem_rdata,

    // Peripheral 1: AES-CBC/CMAC Wrapper (0x03)
    output wire        aes_valid,
    input  wire        aes_ready,
    input  wire [31:0] aes_rdata,

    // Peripheral 2: TRF7964A SPI Master (0x04)
    output wire        spi_valid,
    input  wire        spi_ready,
    input  wire [31:0] spi_rdata,

    // Peripheral 3: General Purpose Timer (0x05)
    output wire        tmr_valid,
    input  wire        tmr_ready,
    input  wire [31:0] tmr_rdata,

    // Peripheral 4: LFSR RNG (0x06)
    output wire        rng_valid,
    input  wire        rng_ready,
    input  wire [31:0] rng_rdata,

    // Peripheral 5: GPIO Controller (0x07)
    output wire        gpio_valid,
    input  wire        gpio_ready,
    input  wire [31:0] gpio_rdata,

    // Peripheral 6: System Watchdog Timer (0x08)
    output wire        wdt_valid,
    input  wire        wdt_ready,
    input  wire [31:0] wdt_rdata
);

    // Identify if access is in the 0x03 to 0x08 external zone
    wire ext_zone = (iomem_addr[31:24] >= 8'h03) && (iomem_addr[31:24] <= 8'h08);
    
    // Valid data requests only (blocks instruction fetches)
    wire data_req = iomem_valid && ext_zone && !iomem_instr;

    // Route Valid signals ONLY to the target peripheral
    assign aes_valid  = data_req && (iomem_addr[31:24] == 8'h03);
    assign spi_valid  = data_req && (iomem_addr[31:24] == 8'h04);
    assign tmr_valid  = data_req && (iomem_addr[31:24] == 8'h05);
    assign rng_valid  = data_req && (iomem_addr[31:24] == 8'h06);
    assign gpio_valid = data_req && (iomem_addr[31:24] == 8'h07);
    assign wdt_valid  = data_req && (iomem_addr[31:24] == 8'h08);

    // Combinational Unmapped Address Protection
    wire mapped   = aes_valid | spi_valid | tmr_valid | rng_valid | gpio_valid | wdt_valid;
    wire unmapped = data_req && !mapped;

    // Strictly Address-Bound Ready & Read-Data Multiplexing
    always @(*) begin
        iomem_ready = 1'b0;
        iomem_rdata = 32'h0000_0000;

        if (ext_zone) begin
            if (iomem_instr) begin
                // Execute-Never (XN) Trap: Trap CPU immediately.
                iomem_ready = iomem_valid;
                iomem_rdata = 32'h0000_0000;
            end else begin
                case (iomem_addr[31:24])
                    8'h03: begin
                        iomem_ready = aes_ready;
                        iomem_rdata = aes_rdata;
                    end
                    8'h04: begin
                        iomem_ready = spi_ready;
                        iomem_rdata = spi_rdata;
                    end
                    8'h05: begin
                        iomem_ready = tmr_ready;
                        iomem_rdata = tmr_rdata;
                    end
                    8'h06: begin
                        iomem_ready = rng_ready;
                        iomem_rdata = rng_rdata;
                    end
                    8'h07: begin
                        iomem_ready = gpio_ready;
                        iomem_rdata = gpio_rdata;
                    end
                    8'h08: begin
                        iomem_ready = wdt_ready;
                        iomem_rdata = wdt_rdata;
                    end
                    default: begin
                        // Safely absorb bad pointers with 0-wait states to prevent SoC hangs
                        iomem_ready = unmapped;
                        iomem_rdata = 32'h0000_0000;
                    end
                endcase
            end
        end
    end
endmodule