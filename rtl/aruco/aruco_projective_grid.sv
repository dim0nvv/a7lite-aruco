`timescale 1ns/1ps
// Exact planar homography at the 36 centers of a 6x6 grid, in row-major order.
// The caller holds the four cyclic corner coordinates (pixels 0..123) constant
// from start through the last valid/advance handshake. invalid ends a bad quad.
module aruco_projective_grid(
    input wire clk, rst, start, advance,
    input wire [6:0] qx [0:3], qy [0:3],
    output wire valid, invalid,
    output reg [6:0] sample_x, sample_y
);
    localparam [3:0] IDLE=0, EDGES=1, PRODUCTS=2, AREA=3, WEIGHT=4,
                     HOMOGENEOUS=5, STEPS=6, ORIGIN=7, ROUND=8,
                     DIVIDE=9, POINT=10, BAD_QUAD=11;
    reg [3:0] state;
    assign valid = state == POINT;
    assign invalid = state == BAD_QUAD;

    // The homogeneous weight of a corner is the (unsigned double) area of
    // the opposite triangle. A strictly convex quad has four equal turn signs.
    reg [1:0] vertex;
    wire [1:0] a = vertex + 2'd1;
    wire [1:0] b = vertex + 2'd2;
    wire [1:0] c = vertex + 2'd3;
    reg signed [7:0] ab_x, ab_y, ac_x, ac_y;
    reg signed [15:0] cross_left, cross_right, turn;
    reg negative_winding;
    wire [15:0] magnitude = turn[15] ? -turn : turn;
    reg [13:0] weight [0:3];

    // U,V are odd integers 1,3,...,11. For each of X,Y,W the numerator
    // is (12-U-V)*H0 + U*H1 + V*H3, where Hi=(wi*xi,wi*yi,wi).
    // H2=H1+H3-H0. Advance the three affine functions by addition.
    reg [20:0] hx [0:3], hy [0:3];
    reg signed [25:0] du_x, du_y, dv_x, dv_y;
    reg signed [18:0] du_w, dv_w;
    reg [24:0] base_x, base_y, nx, ny;
    reg [17:0] base_w, den;
    reg [2:0] column, row;

    // Rounded coordinates lie in [0,123]. Seven trial subtractions produce
    // both quotients in parallel; the divisor starts at 64*den.
    reg [24:0] rem_x, rem_y, divisor;
    wire [25:0] trial_x = {1'b0, rem_x} - {1'b0, divisor};
    wire [25:0] trial_y = {1'b0, rem_y} - {1'b0, divisor};
    reg [2:0] bit_index;

    always @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
        end else begin
            case (state)
                IDLE: if (start) begin
                    vertex <= 0;
                    state <= EDGES;
                end
                EDGES: begin
                    ab_x <= $signed({1'b0,qx[b]}) - $signed({1'b0,qx[a]});
                    ab_y <= $signed({1'b0,qy[b]}) - $signed({1'b0,qy[a]});
                    ac_x <= $signed({1'b0,qx[c]}) - $signed({1'b0,qx[a]});
                    ac_y <= $signed({1'b0,qy[c]}) - $signed({1'b0,qy[a]});
                    state <= PRODUCTS;
                end
                PRODUCTS: begin
                    cross_left <= ab_x * ac_y;
                    cross_right <= ab_y * ac_x;
                    state <= AREA;
                end
                AREA: begin
                    turn <= cross_left - cross_right;
                    state <= WEIGHT;
                end
                WEIGHT: begin
                    if (turn == 0 || (vertex != 0 && turn[15] != negative_winding)) begin
                        state <= BAD_QUAD;
                    end else begin
                        if (vertex == 0) negative_winding <= turn[15];
                        weight[vertex] <= magnitude[13:0];
                        vertex <= vertex + 1'b1;
                        state <= vertex == 3 ? HOMOGENEOUS : EDGES;
                    end
                end
                HOMOGENEOUS: begin
                    hx[vertex] <= weight[vertex] * qx[vertex];
                    hy[vertex] <= weight[vertex] * qy[vertex];
                    // Only corners 0, 1 and 3 enter the affine functions.
                    vertex <= vertex == 0 ? 2'd1 : 2'd3;
                    if (vertex == 3) state <= STEPS;
                end
                STEPS: begin
                    du_x <= ($signed({1'b0,hx[1]}) - $signed({1'b0,hx[0]})) <<< 1;
                    du_y <= ($signed({1'b0,hy[1]}) - $signed({1'b0,hy[0]})) <<< 1;
                    du_w <= ($signed({1'b0,weight[1]}) - $signed({1'b0,weight[0]})) <<< 1;
                    dv_x <= ($signed({1'b0,hx[3]}) - $signed({1'b0,hx[0]})) <<< 1;
                    dv_y <= ($signed({1'b0,hy[3]}) - $signed({1'b0,hy[0]})) <<< 1;
                    dv_w <= ($signed({1'b0,weight[3]}) - $signed({1'b0,weight[0]})) <<< 1;
                    base_x <= 10 * hx[0] + hx[1] + hx[3];
                    base_y <= 10 * hy[0] + hy[1] + hy[3];
                    base_w <= 10 * weight[0] + weight[1] + weight[3];
                    state <= ORIGIN;
                end
                ORIGIN: begin
                    nx <= base_x;
                    ny <= base_y;
                    den <= base_w;
                    column <= 0;
                    row <= 0;
                    state <= ROUND;
                end
                ROUND: begin
                    rem_x <= nx + (den >> 1);
                    rem_y <= ny + (den >> 1);
                    divisor <= {den,6'b0};
                    bit_index <= 6;
                    state <= DIVIDE;
                end
                DIVIDE: begin
                    if (!trial_x[25]) rem_x <= trial_x[24:0];
                    if (!trial_y[25]) rem_y <= trial_y[24:0];
                    sample_x <= {sample_x[5:0], !trial_x[25]};
                    sample_y <= {sample_y[5:0], !trial_y[25]};
                    divisor <= divisor >> 1;
                    bit_index <= bit_index - 1'b1;
                    if (bit_index == 0) state <= POINT;
                end
                POINT: if (advance) begin
                    if (column == 5 && row == 5) begin
                        state <= IDLE;
                    end else begin
                        if (column == 5) begin
                            row <= row + 1'b1;
                            column <= 0;
                            base_x <= base_x + dv_x;
                            base_y <= base_y + dv_y;
                            base_w <= base_w + dv_w;
                            nx <= base_x + dv_x;
                            ny <= base_y + dv_y;
                            den <= base_w + dv_w;
                        end else begin
                            column <= column + 1'b1;
                            nx <= nx + du_x;
                            ny <= ny + du_y;
                            den <= den + du_w;
                        end
                        state <= ROUND;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
