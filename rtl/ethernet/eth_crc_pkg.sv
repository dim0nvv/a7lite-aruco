package eth_crc_pkg;
    function automatic [31:0] crc_byte(input [31:0] crc, input [7:0] data);
        reg [31:0] c;
        begin
            c = crc ^ {24'b0,data};
            for (integer i=0;i<8;i=i+1) c = c[0] ? (c>>1)^32'hedb88320 : c>>1;
            crc_byte = c;
        end
    endfunction
    function automatic checksum_ok(input [31:0] sum);
        reg [16:0] fold;
        begin
            fold = {1'b0,sum[15:0]} + {1'b0,sum[31:16]};
            checksum_ok = (fold[15:0] + fold[16]) == 16'hffff;
        end
    endfunction
endpackage
