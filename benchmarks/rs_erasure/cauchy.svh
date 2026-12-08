// generated: Cauchy matrix C[i][j] = 1/(x_i + y_j) over GF(2^8)/0x11D, x_i = 10+i, y_j = j
function automatic logic [7:0] coef(input int i, input int j);
    case (i * 16 + j)
        0: coef = 8'hdd;
        1: coef = 8'h98;
        2: coef = 8'had;
        3: coef = 8'h9d;
        4: coef = 8'h5d;
        5: coef = 8'h96;
        6: coef = 8'h3d;
        7: coef = 8'haa;
        8: coef = 8'h8e;
        9: coef = 8'hf4;
        16: coef = 8'h98;
        17: coef = 8'hdd;
        18: coef = 8'h9d;
        19: coef = 8'had;
        20: coef = 8'h96;
        21: coef = 8'h5d;
        22: coef = 8'haa;
        23: coef = 8'h3d;
        24: coef = 8'hf4;
        25: coef = 8'h8e;
        32: coef = 8'h3d;
        33: coef = 8'haa;
        34: coef = 8'h5d;
        35: coef = 8'h96;
        36: coef = 8'had;
        37: coef = 8'h9d;
        38: coef = 8'hdd;
        39: coef = 8'h98;
        40: coef = 8'h47;
        41: coef = 8'ha7;
        48: coef = 8'haa;
        49: coef = 8'h3d;
        50: coef = 8'h96;
        51: coef = 8'h5d;
        52: coef = 8'h9d;
        53: coef = 8'had;
        54: coef = 8'h98;
        55: coef = 8'hdd;
        56: coef = 8'ha7;
        57: coef = 8'h47;
        default: coef = 8'h00;
    endcase
endfunction
