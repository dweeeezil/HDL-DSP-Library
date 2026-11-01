// -----------------------------------------------------------------------------
// lib_template_pkg.sv
//
// The template block's stated numbers, in one place (docs/writing_a_block.md),
// so the block, its register binding, its TB and whatever composes it (a
// mixer core) can't disagree. Every library block has one of these.
//
//   LAT            output beat, cycles after its input beat
//   occupancy(n)   cycles the block is busy with one frame, from its input's
//                  first beat (it must be done with frame k before frame k+1
//                  needs what k still uses)
//   fits(...)      whether the block keeps up with the frame rate: checked
//                  at elaboration by the block and by whatever composes it
// -----------------------------------------------------------------------------
package lib_template_pkg;

    localparam int LAT = 3;   // registered beat + gain, product, saturated output

    // One beat in, one beat out, nothing kept between beats: busy only for
    // its input's own span, plus the pipeline.
    function automatic int occupancy(input int span_in);
        return span_in + LAT;
    endfunction

    // A per-beat block always keeps up, as long as its input does (the
    // stream contract: a frame's beats within frame_cycles). Blocks that keep
    // state across beats (a matrix's sample buffer, a filter's history) put
    // their real conditions here.
    function automatic bit fits(input int n, input int span_in, input int frame_cycles);
        return n >= 1 && span_in < frame_cycles;
    endfunction

endpackage
