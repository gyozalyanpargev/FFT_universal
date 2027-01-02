// Сброс: снимается синхронно с clk. rst = 1 активный.
module reset_sync (input clk, input rst_n, output rst);
    reg [2:0] rs;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) rs <= 3'b111; else rs <= {rs[1:0], 1'b0};
    assign rst = rs[2];
endmodule
