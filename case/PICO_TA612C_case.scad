// PICO_TA612C_case.scad
// Two-part enclosure for Waveshare RP2040-Zero + THT USB-A receptacle (lying flat).
// All parts drop in from the top; connector openings are U-notches closed by the lid.
// Lid fits over a stepped rim of the bottom part (outer skirt), no inner lip,
// so nothing collides with the connectors. Glue or friction fit.
//
// MEASURE YOUR PARTS and adjust the parameters marked (measure!).

$fn = 48;

part = "print";             // "print" = both parts laid out for printing,
                            // "bottom", "lid", "assembly" (with ghost parts)

//--------------------------------------------------------------------
// Walls and fits
//--------------------------------------------------------------------

wall     = 2.0;             // side wall thickness
floor_t  = 1.6;             // bottom thickness
lid_t    = 1.6;             // lid plate thickness
clr      = 0.3;             // clearance around parts
fit      = 0.15;            // lid skirt clearance (per side)
c_corner = 2.0;             // 45 deg chamfer of vertical outer corners
c_edge   = 0.8;             // 45 deg chamfer of bottom outer edge and lid top outer edge
step_h   = 2.0;             // lid skirt height (overlap)
step_w   = 1.0;             // lid skirt thickness = outer step on bottom walls

//--------------------------------------------------------------------
// RP2040-Zero
//--------------------------------------------------------------------

zero_l      = 23.0;         // PCB length (USB-C end to rear end)
zero_w      = 17.6;         // PCB width
zero_pcb    = 1.0;          // PCB thickness (measure!)
zero_z      = 1.8;          // PCB bottom above floor (rails), bottom parts up to 1.25 mm
zero_top    = 3.5;          // tallest part above PCB (USB-C 3.2, buttons 2.8)
usbc_h      = 3.2;          // USB-C receptacle height above PCB (measure!)
usbc_open_w = 11.5;         // wall opening for the cable plug overmold
usbc_open_h = 6.5;

//--------------------------------------------------------------------
// USB-A receptacle (front face flush with the outer wall)
//--------------------------------------------------------------------

usba_w    = 13.0;           // shell width (measure!)
usba_h    = 5.8;            // shell height (measure!)
usba_l    = 10.5;           // shell length
usba_pins = 4.0;            // pins sticking out behind the shell
usba_z    = 0.0;            // shell bottom above floor (cut or bend the shield legs)
gap       = 6.0;            // free space between Zero rear edge and USB-A rear edge

//--------------------------------------------------------------------
// Lid options
//--------------------------------------------------------------------

led_hole     = true;        // round hole above the WS2812 LED
led_hole_d   = 2.0;         // hole diameter
led_x        = 15.5;        // LED centre from the Zero USB-C edge (8 mm from rear edge)
led_y        = 9.0;         // LED centre from the Zero long edge (board centre)
led_window   = false;       // alternative: thin lid area above the Zero (LED glows through)
led_window_t = 0.6;         // remaining lid thickness in the window
presser      = true;        // posts holding the Zero rear corners down

//--------------------------------------------------------------------
// Derived dimensions
//--------------------------------------------------------------------

in_w  = max(zero_w, usba_w) + 2 * clr;
in_h  = max(zero_z + zero_pcb + zero_top, usba_z + usba_h) + clr;
out_l = wall + clr + zero_l + gap + usba_l;
out_w = in_w + 2 * wall;
bot_h = floor_t + in_h;
cy    = out_w / 2;

zx0 = wall + clr;           // Zero USB-C end
zx1 = zx0 + zero_l;         // Zero rear end
zy0 = cy - zero_w / 2;
ax0 = zx1 + gap;            // USB-A shell rear end
ay0 = cy - usba_w / 2;

echo(str("Outer size: ", out_l, " x ", out_w, " x ", bot_h + lid_t, " mm"));

//--------------------------------------------------------------------
// Helpers
//--------------------------------------------------------------------

// Outer outline (rectangle with 45 deg chamfered corners), inset by d
module outline(d)
{
    offset(delta = -d)
    {
        polygon([[c_corner, 0], [out_l - c_corner, 0], [out_l, c_corner], [out_l, out_w - c_corner],
                 [out_l - c_corner, out_w], [c_corner, out_w], [0, out_w - c_corner], [0, c_corner]]);
    }
}

module slab(d, z, h)
{
    translate([0, 0, z])
    {
        linear_extrude(height = h)
        {
            outline(d);
        }
    }
}

// Prism of outline inset d, with optional 45 deg chamfer at bottom (cb) and top (ct) edge
module prism(d, z, h, cb, ct)
{
    hull()
    {
        slab(d + cb, z, 0.01);
        slab(d, z + cb, h - cb - ct);
        slab(d + ct, z + h - 0.01, 0.01);
    }
}

// Connector openings, used for both parts (assembly coordinates)
module openings()
{
    // USB-C: opening for the cable plug overmold, may cut slightly into the lid
    zc = floor_t + zero_z + zero_pcb + usbc_h / 2;
    translate([-1, cy - usbc_open_w / 2, zc - usbc_open_h / 2])
    {
        cube([wall + 1.01, usbc_open_w, usbc_open_h]);
    }

    // USB-A: shell-sized notch from the shell bottom up to the lid plate
    za = floor_t + usba_z - 0.2;
    translate([out_l - wall - 1, ay0 - 0.2, za])
    {
        cube([wall + 2, usba_w + 0.4, bot_h - za + 0.01]);
    }
}

//--------------------------------------------------------------------
// Bottom part
//--------------------------------------------------------------------

module bottom()
{
    difference()
    {
        union()
        {
            prism(0, 0, bot_h - step_h, c_edge, 0);
            slab(step_w, bot_h - step_h - 0.01, step_h + 0.01);
        }
        translate([wall, wall, floor_t])
        {
            cube([out_l - 2 * wall, in_w, in_h + 1]);
        }
        openings();		
			translate([34.5, 5.5, 1.2]) cube([6.5, 3.5, 0.5]); 
			translate([34.5, 13, 1.2]) cube([6.5, 3.5, 0.5]);
			
    }

    // All inner features run into a wall or into each other (robust print, no loose posts)

    stop_x0 = zx1 + clr;                // Zero rear stop
    stop_x1 = stop_x0 + 1.2;

    // Zero support rails under the long PCB edges, from the USB-C end wall to the rear stops,
    // widened outwards to the side walls
    for (side = [0, 1])
    {
        y0 = (side == 0) ? wall - 0.01 : zy0 + zero_w - 1.5;
        y1 = (side == 0) ? zy0 + 1.5 : out_w - wall + 0.01;
        translate([wall - 0.01, y0, floor_t - 0.01])
        {
            cube([stop_x1 - wall + 0.01, y1 - y0, zero_z + 0.01]);
        }
    }

    // Zero rear stops at the corners, from the side walls inwards (wires pass in the middle)
    for (side = [0, 1])
    {
        y0 = (side == 0) ? wall - 0.01 : zy0 + zero_w - 3;
        y1 = (side == 0) ? zy0 + 3 : out_w - wall + 0.01;
        translate([stop_x0, y0, floor_t - 0.01])
        {
            cube([stop_x1 - stop_x0, y1 - y0, zero_z + zero_pcb + 1.0]);
        }
    }

    // USB-A: side rails from the front wall back to the rear stops, and rear stops
    // reaching from the side walls over the shell edges (pins stay free in the middle)
    ast_x0 = ax0 - 1.5;
    ast_x1 = ax0 - 0.1;
    for (side = [0, 1])
    {
        ry0 = (side == 0) ? wall - 0.01 : ay0 + usba_w + clr / 2;
        ry1 = (side == 0) ? ay0 - clr / 2 : out_w - wall + 0.01;
        translate([ast_x0, ry0, floor_t - 0.01])
        {
            cube([out_l - wall - ast_x0 + 0.01, ry1 - ry0, usba_z + usba_h * 0.6]);
        }

        sy0 = (side == 0) ? wall - 0.01 : ay0 + usba_w - 2;
        sy1 = (side == 0) ? ay0 + 2 : out_w - wall + 0.01;
        translate([ast_x0, sy0, floor_t - 0.01])
        {
            cube([ast_x1 - ast_x0, sy1 - sy0, usba_z + usba_h * 0.8]);
        }
    }
}

//--------------------------------------------------------------------
// Lid (assembly coordinates, flipped for printing)
//--------------------------------------------------------------------

module lid()
{
    sk = step_w - fit;

    difference()
    {
        union()
        {
            prism(0, bot_h, lid_t, 0, c_edge);
            difference()
            {
                slab(0, bot_h - step_h, step_h + 0.01);
                slab(sk, bot_h - step_h - 1, step_h + 1.01);
            }
        }
        if (led_window)
        {
            translate([zx0 + 1, zy0 + 1, bot_h - 0.01])
            {
                cube([zero_l - 2, zero_w - 2, lid_t - led_window_t + 0.01]);
            }
        }
        if (led_hole)
        {
            translate([zx0 + led_x, zy0 + led_y, bot_h - 1])
            {
                cylinder(d = led_hole_d, h = lid_t + 2);
            }
        }
        openings();
    }

    // Blocks pressing the Zero rear corners down, widened out to the side walls
    // (fit clearance to the bottom part walls)
    if (presser)
    {
        ztop = floor_t + zero_z + zero_pcb + 0.2;
        for (side = [0, 1])
        {
            y0 = (side == 0) ? wall + fit : zy0 + zero_w - 2;
            y1 = (side == 0) ? zy0 + 2 : out_w - wall - fit;
            translate([zx1 - 3, y0, ztop])
            {
                cube([3, y1 - y0, bot_h - ztop + 0.01]);
            }
        }

        // Blocks over the USB-A shell edges, from the side walls inwards
        atop = floor_t + usba_z + usba_h + 0.1;
        if (bot_h - atop > 0.2)
        {
            for (side = [0, 1])
            {
                y0 = (side == 0) ? wall + fit : ay0 + usba_w - 1.5;
                y1 = (side == 0) ? ay0 + 1.5 : out_w - wall - fit;
                translate([ax0 + 1, y0, atop])
                {
                    cube([out_l - wall - fit - ax0 - 1, y1 - y0, bot_h - atop + 0.01]);
                }
            }
        }
    }
}

//--------------------------------------------------------------------
// Ghost parts for the assembly view
//--------------------------------------------------------------------

module ghosts()
{
    color("green", 0.6)
    {
        translate([zx0, zy0, floor_t + zero_z])
        {
            cube([zero_l, zero_w, zero_pcb]);
        }
    }
    color("silver", 0.8)
    {
        translate([zx0, cy - 4.5, floor_t + zero_z + zero_pcb])
        {
            cube([7.3, 9, usbc_h]);
        }
        translate([ax0, ay0, floor_t + usba_z])
        {
            cube([usba_l, usba_w, usba_h]);
        }
    }
    color("gold")
    {
        for (i = [0 : 3])
        {
            translate([ax0 - usba_pins, cy - 3.75 + i * 2.5 - 0.3, floor_t + usba_z + 1])
            {
                cube([usba_pins, 0.6, 0.3]);
            }
        }
    }
}

//--------------------------------------------------------------------
// Output
//--------------------------------------------------------------------

if (part == "bottom")
{
    bottom();	 
}
else if (part == "lid")
{
    translate([0, out_w, bot_h + lid_t])
    {
        rotate([180, 0, 0])
        {
            lid();
        }
    }
}
else if (part == "assembly")
{
    color("SteelBlue")
    {
        bottom();
    }
    color("LightBlue", 0.35)
    {
        lid();
    }
    ghosts();
}
else
{
	difference()
	{
    bottom();
	 translate([28, 4.5, 3.6]) cube([6.5, 13.2, 3.5]);
	 }
    translate([0, 2 * out_w + 5, bot_h + lid_t])
    {
        rotate([180, 0, 0])
        {
            lid();
        }
    }
}
