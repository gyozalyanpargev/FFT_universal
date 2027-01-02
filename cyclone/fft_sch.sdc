create_clock -name clk -period 10.000 [get_ports clk]
create_clock -name spi_sck -period 40.000 [get_ports spi_sck]
derive_clock_uncertainty
set_clock_groups -asynchronous -group {clk} -group {spi_sck}

# SPI rezhim 0: dannye menyayutsya po spadu, chitayutsya po frontu
set_input_delay  -clock spi_sck -clock_fall -max 5.0 [get_ports spi_mosi]
set_input_delay  -clock spi_sck -clock_fall -min 0.0 [get_ports spi_mosi]
set_output_delay -clock spi_sck -max 6.0 [get_ports spi_miso]
set_output_delay -clock spi_sck -min 0.0 [get_ports spi_miso]
set_false_path -from [get_ports {spi_cs_n rst_n}]
set_false_path -to [get_ports drdy]

# vhod ACP poka ne naznachen
set_false_path -from [get_ports {adc_valid adc_x0[*] adc_x1[*]}]
