    function integer shift(input integer i, input integer j);
        case (i*6 + j)
            0: shift = 228;
            1: shift = 51;
            2: shift = 563;
            3: shift = 501;
            4: shift = 457;
            5: shift = 285;
            6: shift = 209;
            7: shift = 178;
            8: shift = 864;
            9: shift = 65;
            10: shift = 61;
            11: shift = 191;
            12: shift = 447;
            13: shift = 476;
            14: shift = 54;
            15: shift = 407;
            16: shift = 859;
            17: shift = 451;
            default: shift = 0;
        endcase
    endfunction
