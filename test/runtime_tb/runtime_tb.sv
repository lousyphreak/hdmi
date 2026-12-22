// Flattens the interface of the hdmi module for runtime_tb.cpp.
module runtime_tb (
    input logic clk_pixel,
    input logic clk_audio,
    input logic reset,
    input logic [12:0] h_active, h_front, h_sync, h_total,
    input logic [11:0] v_active, v_front, v_sync, v_total,
    input logic hsync_positive, vsync_positive, dvi,
    input logic [6:0] video_id_code,
    input logic [1:0] rgb_quantization_range,
    input logic [15:0] audio_sample,
    output logic [9:0] tmds [2:0],
    output logic [12:0] frame_width, screen_width,
    output logic [11:0] frame_height, screen_height
);

hdmi_pkg::video_mode_t video_mode;
assign video_mode = '{h_active, h_front, h_sync, h_total, v_active, v_front, v_sync, v_total,
    hsync_positive, vsync_positive, video_id_code, rgb_quantization_range, dvi};

logic [12:0] cx;
logic [11:0] cy;
logic [23:0] rgb;
always_ff @(posedge clk_pixel)
    rgb <= {cx[7:0] ^ cy[7:0], cy[7:0], cx[7:0] + 8'(cx[12:8])};

logic [15:0] audio_sample_word [1:0];
assign audio_sample_word[0] = audio_sample;
assign audio_sample_word[1] = ~audio_sample;

hdmi #(.AUDIO_RATE(48000)) hdmi (
    .clk_pixel_x5(1'b0), .clk_pixel(clk_pixel), .clk_audio(clk_audio), .reset(reset), .video_mode(video_mode),
    .rgb(rgb), .audio_sample_word(audio_sample_word), .tmds(), .tmds_clock(), .cx(cx), .cy(cy),
    .frame_width(frame_width), .frame_height(frame_height), .screen_width(screen_width), .screen_height(screen_height)
);
assign tmds = hdmi.tmds_internal;

endmodule
