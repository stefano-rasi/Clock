import math

import cadquery as cq

class Shapes:
    CUT_MARGIN = 0.001

    ENDSHAKE = 0.5

    TENON_DEPTH = 3
    JOINT_CLEARANCE = 0.15

    PIPE_WALL = 1.2

    ARBOR_DIAMETER = 3
    ARBOR_FREE_DIAMETER = 3.3
    ARBOR_PRESS_DIAMETER = 2.9

    def polar(self, radius, angle):
        return (radius*math.cos(angle), radius*math.sin(angle))

    def block(self, x, y, z):
        return cq.Workplane('XY').box(x, y, z, centered=(True, True, False))

    def cylinder(self, radius, height):
        return cq.Workplane('XY').circle(radius).extrude(height)

    def ring(self, outer_radius, inner_radius, height):
        return cq.Workplane('XY').circle(outer_radius).circle(inner_radius).extrude(height)

    def bore(self, shape, diameter, height):
        return shape.cut(self.cylinder(diameter/2, height + self.CUT_MARGIN*2).translate((0, 0, -self.CUT_MARGIN)))

    def mortise(self, x, y, depth):
        return self.block(x + self.JOINT_CLEARANCE*2, y + self.JOINT_CLEARANCE*2, depth + self.JOINT_CLEARANCE + self.CUT_MARGIN)

    def tenoned(self, x, y, length, tenon_x, tenon_y):
        return (
            self.block(x, y, length)
            .union(self.block(tenon_x, tenon_y, self.TENON_DEPTH).translate((0, 0, -self.TENON_DEPTH)))
            .union(self.block(tenon_x, tenon_y, self.TENON_DEPTH).translate((0, 0, length)))
        )

    def spokes(self, count, width, length, height):
        spoke = cq.Workplane('XY').center(length/2, 0).rect(length, width).extrude(height)

        result = spoke

        for index in range(1, count):
            result = result.union(spoke.rotate((0, 0, 0), (0, 0, 1), index*360/count))

        return result

    def spacer(self, length):
        return self.ring(self.ARBOR_FREE_DIAMETER/2 + self.PIPE_WALL, self.ARBOR_FREE_DIAMETER/2, length)

class Gearing(Shapes):
    WHEEL_RIM = 4
    WHEEL_TEETH = 56
    WHEEL_MODULE = 2
    WHEEL_SPOKES = 4
    WHEEL_ADDENDUM = 1.3
    WHEEL_THICKNESS = 4
    WHEEL_SPOKE_WIDTH = 5
    WHEEL_HUB_DIAMETER = 10
    WHEEL_FLANK_SAMPLES = 8

    MESH_CLEARANCE = 0.15
    ROOT_CLEARANCE = 0.8

    LANTERN_GAP = 1
    LANTERN_RIM = 1.2
    LANTERN_PINS = 7
    LANTERN_PIN_FIT = 0.05
    LANTERN_PIN_DIAMETER = 2.5
    LANTERN_CORE_DIAMETER = 6.4
    LANTERN_CORE_CLEARANCE = 0.4
    LANTERN_DISC_THICKNESS = 1.6

    DRUM_GAP = 0.3
    DRUM_LENGTH = 16
    DRUM_DIAMETER = 30
    DRUM_CORD_HOLE = 2
    DRUM_FLANGE_DIAMETER = 44
    DRUM_FLANGE_THICKNESS = 1.5

    RATCHET_TEETH = 16
    RATCHET_DIAMETER = 28
    RATCHET_THICKNESS = 4
    RATCHET_RING_WALL = 2
    RATCHET_TOOTH_HEIGHT = 2
    RATCHET_RING_DIAMETER = 44

    PAWL_COUNT = 2
    PAWL_ANGLE = 30
    PAWL_THICKNESS = 1.2

    GREAT_WHEEL_CENTER_DIAMETER = 52

    WEIGHT_WALL = 1.6
    WEIGHT_HEIGHT = 140
    WEIGHT_DIAMETER = 70
    WEIGHT_EAR_SIZE = 12
    WEIGHT_EAR_HOLE = 4

    def __init__(self):
        self.ratio = self.WHEEL_TEETH/self.LANTERN_PINS

        assert self.ratio == int(self.ratio), 'WHEEL_TEETH must be a multiple of LANTERN_PINS'
        assert self.RATCHET_TEETH % self.PAWL_COUNT == 0, 'every pawl must sit on a tooth'

        self.wheel_radius = self.WHEEL_MODULE*self.WHEEL_TEETH/2
        self.pinion_radius = self.WHEEL_MODULE*self.LANTERN_PINS/2
        self.center_distance = self.wheel_radius + self.pinion_radius

        self.pin_radius = self.LANTERN_PIN_DIAMETER/2
        self.mesh_radius = self.pin_radius + self.MESH_CLEARANCE

        self.wheel_root = self.wheel_radius - self.mesh_radius - self.ROOT_CLEARANCE
        self.wheel_outer = self.wheel_radius + self.WHEEL_ADDENDUM*self.WHEEL_MODULE
        self.wheel_rim_inner = self.wheel_root - self.WHEEL_RIM

        assert (
            self.LANTERN_CORE_DIAMETER/2 + self.LANTERN_CORE_CLEARANCE
            <= self.pinion_radius - self.WHEEL_ADDENDUM*self.WHEEL_MODULE
        ), 'wheel teeth would hit the lantern core'

        self.pin_length = self.WHEEL_THICKNESS + self.LANTERN_GAP*2
        self.lantern_length = self.pin_length + self.LANTERN_DISC_THICKNESS*2
        self.lantern_disc_radius = self.pinion_radius + self.pin_radius + self.LANTERN_RIM

        self.drum_radius = self.DRUM_DIAMETER/2
        self.drum_flange_radius = self.DRUM_FLANGE_DIAMETER/2
        self.drum_cone = self.drum_flange_radius - self.drum_radius
        self.drum_ratchet_thickness = self.RATCHET_THICKNESS - self.DRUM_GAP
        self.drum_length = (
            self.drum_ratchet_thickness
            + self.DRUM_FLANGE_THICKNESS*2
            + self.drum_cone*2
            + self.DRUM_LENGTH
        )
        self.drum_barrel_center = self.drum_ratchet_thickness + self.DRUM_FLANGE_THICKNESS + self.drum_cone + self.DRUM_LENGTH/2

        self.ratchet_outer = self.RATCHET_DIAMETER/2
        self.ratchet_root = self.ratchet_outer - self.RATCHET_TOOTH_HEIGHT
        self.ratchet_ring_outer = self.RATCHET_RING_DIAMETER/2
        self.ratchet_ring_inner = self.ratchet_ring_outer - self.RATCHET_RING_WALL

        assert self.GREAT_WHEEL_CENTER_DIAMETER > self.RATCHET_RING_DIAMETER, 'the ratchet ring needs a solid base'

    def flank(self, teeth):
        R = self.wheel_radius
        r = self.pinion_radius
        k = (R + r)/r

        start = -math.pi/teeth

        points = []

        for index in range(1, 400):
            t = 0.4*index/400

            px = (R + r)*math.cos(t) - r*math.cos(k*t)
            py = (R + r)*math.sin(t) - r*math.sin(k*t)

            dx = (R + r)*(math.sin(k*t) - math.sin(t))
            dy = (R + r)*(math.cos(t) - math.cos(k*t))

            length = math.hypot(dx, dy)
            nx, ny = -dy/length, dx/length

            if nx*-py + ny*px < 0:
                nx, ny = -nx, -ny

            qx = px + self.mesh_radius*nx
            qy = py + self.mesh_radius*ny

            angle = math.atan2(qy, qx) + start
            radius = math.hypot(qx, qy)

            if angle >= 0 or radius >= self.wheel_outer:
                break

            if not points or radius > points[-1][0] + 1e-3:
                points.append((radius, angle))

        step = max(1, len(points)//self.WHEEL_FLANK_SAMPLES)

        return points[::step] + [points[-1]] if (len(points) - 1) % step else points[::step]

    def wheel_outline(self, teeth):
        flank = self.flank(teeth)

        tip_radius, tip_angle = flank[-1]
        root_angle = flank[0][1]

        tooth = [(self.wheel_root, root_angle)] + flank

        if tip_angle < -1e-3:
            tooth += [(self.wheel_outer, tip_angle/2), (self.wheel_outer, 0), (self.wheel_outer, -tip_angle/2)]

        tooth += [(radius, -angle) for radius, angle in reversed(flank)] + [(self.wheel_root, -root_angle)]

        points = []

        for index in range(teeth):
            offset = 2*math.pi*index/teeth

            points += [self.polar(radius, angle + offset) for radius, angle in tooth]
            points.append(self.polar(self.wheel_root, offset + math.pi/teeth))

        return points

    def wheel(self, hub_radius=None, center_radius=None, bore=None):
        hub_radius = hub_radius or self.WHEEL_HUB_DIAMETER/2
        bore = bore or self.ARBOR_PRESS_DIAMETER

        thickness = self.WHEEL_THICKNESS

        wheel = (
            cq.Workplane('XY')
            .polyline(self.wheel_outline(self.WHEEL_TEETH))
            .close()
            .extrude(thickness)
            .cut(self.cylinder(self.wheel_rim_inner, thickness + self.CUT_MARGIN*2).translate((0, 0, -self.CUT_MARGIN)))
            .union(self.cylinder(center_radius or hub_radius, thickness))
            .union(self.spokes(self.WHEEL_SPOKES, self.WHEEL_SPOKE_WIDTH, self.wheel_rim_inner + self.WHEEL_RIM/2, thickness))
        )

        return self.bore(wheel, bore, thickness)

    def lantern(self):
        disc = self.LANTERN_DISC_THICKNESS

        lantern = (
            self.cylinder(self.lantern_disc_radius, disc)
            .union(self.cylinder(self.LANTERN_CORE_DIAMETER/2, disc + self.pin_length))
        )

        pin = self.cylinder(self.pin_radius, self.lantern_length)

        for index in range(self.LANTERN_PINS):
            angle = 2*math.pi*index/self.LANTERN_PINS

            lantern = lantern.union(pin.translate((*self.polar(self.pinion_radius, angle), 0)))

        return self.bore(lantern, self.ARBOR_PRESS_DIAMETER, self.lantern_length)

    def lantern_cap(self):
        disc = self.LANTERN_DISC_THICKNESS

        cap = self.cylinder(self.lantern_disc_radius, disc)

        hole = self.cylinder(self.pin_radius + self.LANTERN_PIN_FIT, disc + self.CUT_MARGIN*2).translate((0, 0, -self.CUT_MARGIN))

        for index in range(self.LANTERN_PINS):
            angle = 2*math.pi*index/self.LANTERN_PINS

            cap = cap.cut(hole.translate((*self.polar(self.pinion_radius, angle), 0)))

        return self.bore(cap, self.ARBOR_FREE_DIAMETER, disc)

    def assembled_lantern(self):
        return self.lantern().union(self.lantern_cap().translate((0, 0, self.LANTERN_DISC_THICKNESS + self.pin_length)))

    def pawl(self, angle):
        beta = math.radians(self.PAWL_ANGLE)

        tip_radius = (self.ratchet_root + self.ratchet_outer)/2

        dx, dy = math.sin(beta), -math.cos(beta)

        anchor_radius = self.ratchet_ring_inner + self.RATCHET_RING_WALL/2

        projection = tip_radius*dx
        length = -projection + math.sqrt(projection**2 - tip_radius**2 + anchor_radius**2)

        nx, ny = -dy*self.PAWL_THICKNESS/2, dx*self.PAWL_THICKNESS/2

        ex, ey = tip_radius + length*dx, length*dy

        points = [
            (tip_radius - nx, -ny),
            (tip_radius + nx, ny),
            (ex + nx, ey + ny),
            (ex - nx, ey - ny)
        ]

        return (
            cq.Workplane('XY')
            .polyline(points)
            .close()
            .extrude(self.drum_ratchet_thickness)
            .rotate((0, 0, 0), (0, 0, 1), angle)
        )

    def great_wheel(self):
        wheel = self.wheel(center_radius=self.GREAT_WHEEL_CENTER_DIAMETER/2)

        click = self.ring(self.ratchet_ring_outer, self.ratchet_ring_inner, self.drum_ratchet_thickness)

        for index in range(self.PAWL_COUNT):
            click = click.union(self.pawl(index*360/self.PAWL_COUNT))

        return wheel.union(click.translate((0, 0, self.WHEEL_THICKNESS)))

    def second_wheel(self, boss):
        wheel = self.wheel()

        return wheel.union(
            self.ring(self.WHEEL_HUB_DIAMETER/2, self.ARBOR_PRESS_DIAMETER/2, boss)
            .translate((0, 0, self.WHEEL_THICKNESS))
        )

    def ratchet(self):
        points = []

        for index in range(self.RATCHET_TEETH):
            angle = 2*math.pi*index/self.RATCHET_TEETH

            points += [self.polar(self.ratchet_root, angle), self.polar(self.ratchet_outer, angle)]

        return cq.Workplane('XY').polyline(points).close().extrude(self.drum_ratchet_thickness)

    def drum(self):
        z = self.drum_ratchet_thickness

        profile = [
            (0, z),
            (self.drum_flange_radius, z),
            (self.drum_flange_radius, z + self.DRUM_FLANGE_THICKNESS),
            (self.drum_radius, z + self.DRUM_FLANGE_THICKNESS + self.drum_cone),
            (self.drum_radius, z + self.DRUM_FLANGE_THICKNESS + self.drum_cone + self.DRUM_LENGTH),
            (self.drum_flange_radius, self.drum_length - self.DRUM_FLANGE_THICKNESS),
            (self.drum_flange_radius, self.drum_length),
            (0, self.drum_length)
        ]

        body = cq.Workplane('XZ').polyline(profile).close().revolve(360, (0, 0, 0), (0, 1, 0))

        cord_hole = (
            self.cylinder(self.DRUM_CORD_HOLE/2, self.drum_cone + self.DRUM_FLANGE_THICKNESS + self.CUT_MARGIN)
            .translate((-(self.drum_radius + self.DRUM_CORD_HOLE), 0, self.drum_length - self.drum_cone - self.DRUM_FLANGE_THICKNESS))
        )

        drum = body.union(self.ratchet()).cut(cord_hole)

        return self.bore(drum, self.ARBOR_FREE_DIAMETER, self.drum_length)

    def weight(self):
        radius = self.WEIGHT_DIAMETER/2
        ear = self.WEIGHT_EAR_SIZE

        can = (
            self.cylinder(radius, self.WEIGHT_HEIGHT)
            .cut(self.cylinder(radius - self.WEIGHT_WALL, self.WEIGHT_HEIGHT).translate((0, 0, self.WEIGHT_WALL)))
        )

        hole = (
            cq.Workplane('YZ')
            .circle(self.WEIGHT_EAR_HOLE/2)
            .extrude(radius + 1, both=True)
            .translate((0, 0, self.WEIGHT_HEIGHT + ear/2))
        )

        for side in (-1, 1):
            can = can.union(
                self.block(self.WEIGHT_WALL*2, ear, ear)
                .translate((side*(radius - self.WEIGHT_WALL), 0, self.WEIGHT_HEIGHT))
            )

        return can.cut(hole)

class Escapement(Shapes):
    CROWN_DROP = 0.5
    CROWN_TEETH = 21
    CROWN_SPOKES = 4
    CROWN_TOOTH_TIP = 0.8
    CROWN_TOOTH_BASE = 0.7
    CROWN_SPOKE_WIDTH = 5
    CROWN_TOOTH_WIDTH = 3
    CROWN_TOOTH_HEIGHT = 6
    CROWN_HUB_DIAMETER = 8
    CROWN_RIM_WIDTH = 4
    CROWN_DISC_THICKNESS = 3

    VERGE_OFFSET = 4
    VERGE_PALLET_ANGLE = 90
    VERGE_ESCAPE_ANGLE = 60

    PALLET_MARGIN = 1.5
    PALLET_THICKNESS = 1.6
    PALLET_HUB_DIAMETER = 7

    FOLIOT_WIDTH = 6
    FOLIOT_HEIGHT = 6
    FOLIOT_LENGTH = 160
    FOLIOT_CLEARANCE = 3
    FOLIOT_MAX_SWING = 60
    FOLIOT_HUB_HEIGHT = 10
    FOLIOT_HUB_DIAMETER = 12
    FOLIOT_NOTCH_START = 44
    FOLIOT_NOTCH_DEPTH = 1.5
    FOLIOT_NOTCH_WIDTH = 2
    FOLIOT_NOTCH_SPACING = 4

    REGULATOR_NUTS = 3
    REGULATOR_WALL = 2
    REGULATOR_FLOOR = 2
    REGULATOR_NUT_FIT = 0.2
    REGULATOR_CLEARANCE = 0.3
    REGULATOR_NUT_FLATS = 17
    REGULATOR_NUT_THICKNESS = 8

    COCK_REACH = 24
    COCK_SPINE = 8
    COCK_THICKNESS = 8
    COCK_CLEARANCE = 2
    COCK_ARM_HEIGHT = 8
    COCK_BASE_HEIGHT = 20
    COCK_PIVOT_DEPTH = 8
    COCK_TENON_WIDTH = 4
    COCK_TENON_HEIGHT = 6
    COCK_ARM_OVERHANG = 6

    def __init__(self, clock):
        self.clock = clock

        assert self.CROWN_TEETH % 2 == 1, 'CROWN_TEETH must be odd so the pallets alternate'

        self.regulator_pocket_corners = (self.REGULATOR_NUT_FLATS + self.REGULATOR_NUT_FIT*2)/math.cos(math.radians(30))
        self.regulator_pocket_depth = self.REGULATOR_NUTS*self.REGULATOR_NUT_THICKNESS + self.REGULATOR_NUT_FIT
        self.regulator_size = self.regulator_pocket_corners + self.REGULATOR_WALL*2

        escape = math.radians(self.VERGE_ESCAPE_ANGLE)
        spread = math.radians(self.VERGE_PALLET_ANGLE)

        assert spread < 2*escape, 'pallets too far apart: the crown wheel would run free'

        self.pallet_length = self.VERGE_OFFSET/math.cos(escape)
        self.pallet_height = self.CROWN_TOOTH_WIDTH + self.PALLET_MARGIN*2

        self.crown_lift = self.VERGE_OFFSET*(math.tan(escape) - math.tan(spread - escape))
        self.crown_pitch = 2*(self.crown_lift + self.CROWN_DROP)
        self.crown_radius = self.CROWN_TEETH*self.crown_pitch/(2*math.pi)
        self.crown_outer = self.crown_radius + self.CROWN_TOOTH_WIDTH/2
        self.crown_depth = self.CROWN_DISC_THICKNESS + self.CROWN_TOOTH_HEIGHT

        assert self.PALLET_HUB_DIAMETER/2 < self.VERGE_OFFSET, 'pallet hub would hit the crown teeth'
        assert self.pallet_length - self.VERGE_OFFSET < self.CROWN_TOOTH_HEIGHT - 1, 'pallets would hit the crown disc'

        assert (
            self.COCK_REACH*math.cos(math.radians(self.FOLIOT_MAX_SWING))
            > self.FOLIOT_WIDTH/2 + self.COCK_SPINE*math.sqrt(2)/2
        ), 'the foliot would hit the verge cock'
        assert (
            self.FOLIOT_NOTCH_START - self.regulator_size/2
            > self.COCK_REACH + self.COCK_SPINE*math.sqrt(2)/2
        ), 'the regulating weights would hit the verge cock'

        self.foliot_notches = [
            self.FOLIOT_NOTCH_START + i*self.FOLIOT_NOTCH_SPACING
            for i in range(int((self.FOLIOT_LENGTH/2 - self.regulator_size/2 - self.FOLIOT_NOTCH_START)/self.FOLIOT_NOTCH_SPACING) + 1)
        ]

    def crown_tooth(self, angle):
        base = self.CROWN_TOOTH_BASE*self.crown_pitch
        height = self.CROWN_TOOTH_HEIGHT

        plane = cq.Plane(
            origin=(self.crown_radius*math.cos(angle), self.crown_radius*math.sin(angle), self.CROWN_DISC_THICKNESS),
            xDir=(-math.sin(angle), math.cos(angle), 0),
            normal=(math.cos(angle), math.sin(angle), 0)
        )

        return (
            cq.Workplane(plane)
            .polyline([
                (-base/2, -self.CUT_MARGIN),
                (base/2, -self.CUT_MARGIN),
                (-base/2 + self.CROWN_TOOTH_TIP, height),
                (-base/2, height)
            ])
            .close()
            .extrude(self.CROWN_TOOTH_WIDTH/2, both=True)
        )

    def crown_wheel(self):
        disc = self.CROWN_DISC_THICKNESS
        rim_inner = self.crown_radius - self.CROWN_TOOTH_WIDTH/2 - self.CROWN_RIM_WIDTH/2

        crown = (
            self.ring(self.crown_outer, rim_inner, disc)
            .union(self.spokes(self.CROWN_SPOKES, self.CROWN_SPOKE_WIDTH, rim_inner + 1, disc))
            .union(self.cylinder(self.CROWN_HUB_DIAMETER/2, self.crown_depth - 1))
        )

        for index in range(self.CROWN_TEETH):
            crown = crown.union(self.crown_tooth(2*math.pi*index/self.CROWN_TEETH))

        return self.bore(crown, self.ARBOR_PRESS_DIAMETER, self.crown_depth)

    def pallet(self):
        flag = (
            cq.Workplane('XY')
            .center(self.pallet_length/2, 0)
            .rect(self.pallet_length, self.PALLET_THICKNESS)
            .extrude(self.pallet_height)
        )

        pallet = self.cylinder(self.PALLET_HUB_DIAMETER/2, self.pallet_height).union(flag)

        return self.bore(pallet, self.ARBOR_PRESS_DIAMETER, self.pallet_height)

    def foliot(self):
        bar = self.block(self.FOLIOT_LENGTH, self.FOLIOT_WIDTH, self.FOLIOT_HEIGHT)

        foliot = bar.union(self.cylinder(self.FOLIOT_HUB_DIAMETER/2, self.FOLIOT_HUB_HEIGHT))

        notch = self.block(self.FOLIOT_NOTCH_WIDTH, self.FOLIOT_WIDTH + 1, self.FOLIOT_NOTCH_DEPTH + self.CUT_MARGIN)

        for x in self.foliot_notches:
            for side in (-1, 1):
                foliot = foliot.cut(notch.translate((side*x, 0, self.FOLIOT_HEIGHT - self.FOLIOT_NOTCH_DEPTH)))

        return self.bore(foliot, self.ARBOR_PRESS_DIAMETER, self.FOLIOT_HUB_HEIGHT)

    def regulating_weight(self):
        slot_width = self.FOLIOT_WIDTH + self.REGULATOR_CLEARANCE*2
        slot_height = self.FOLIOT_HEIGHT + self.REGULATOR_CLEARANCE

        size = self.regulator_size
        height = slot_height + self.REGULATOR_FLOOR + self.regulator_pocket_depth

        key = self.block(
            self.FOLIOT_NOTCH_WIDTH - self.REGULATOR_CLEARANCE*2,
            slot_width,
            self.FOLIOT_NOTCH_DEPTH - self.REGULATOR_CLEARANCE
        ).translate((0, 0, slot_height - self.FOLIOT_NOTCH_DEPTH + self.REGULATOR_CLEARANCE))

        slot = (
            self.block(size + 1, slot_width, slot_height + self.CUT_MARGIN)
            .translate((0, 0, -self.CUT_MARGIN))
            .cut(key)
        )

        pocket = (
            cq.Workplane('XY')
            .polygon(6, self.regulator_pocket_corners)
            .extrude(self.regulator_pocket_depth + self.CUT_MARGIN)
            .translate((0, 0, height - self.regulator_pocket_depth))
        )

        return self.block(size, size, height).cut(slot).cut(pocket)

    def cock_tenon_heights(self):
        clock = self.clock

        margin = (self.COCK_BASE_HEIGHT/2 - self.COCK_TENON_HEIGHT)/2

        return [
            clock.z_cock_base + margin + self.COCK_TENON_HEIGHT/2,
            clock.z_cock_base_top - margin - self.COCK_TENON_HEIGHT/2
        ]

    def cock_box(self, y0, y1, z0, z1):
        return self.block(self.COCK_THICKNESS, y1 - y0, z1 - z0).translate((0, (y0 + y1)/2, z0))

    def verge_cock(self):
        clock = self.clock

        spine_back = clock.y_spine + self.COCK_SPINE/2

        cock = (
            self.cock_box(clock.y_back_face, spine_back, clock.z_cock_base, clock.z_cock_base_top)
            .union(self.cock_box(clock.y_spine - self.COCK_SPINE/2, spine_back, clock.z_cock_base, clock.z_cock_top))
            .union(self.cock_box(clock.y_verge - self.COCK_ARM_OVERHANG, spine_back, clock.z_cock_arm, clock.z_cock_top))
        )

        for z in self.cock_tenon_heights():
            cock = cock.union(
                self.block(self.COCK_TENON_WIDTH, self.TENON_DEPTH, self.COCK_TENON_HEIGHT)
                .translate((0, clock.y_back_face - self.TENON_DEPTH/2, z - self.COCK_TENON_HEIGHT/2))
            )

        pivot = (
            self.cylinder(self.ARBOR_FREE_DIAMETER/2, self.COCK_PIVOT_DEPTH + self.CUT_MARGIN)
            .translate((0, clock.y_verge, clock.z_cock_base_top - self.COCK_PIVOT_DEPTH))
        )

        bearing = (
            self.cylinder(self.ARBOR_FREE_DIAMETER/2, self.COCK_ARM_HEIGHT + self.CUT_MARGIN*2)
            .translate((0, clock.y_verge, clock.z_cock_arm - self.CUT_MARGIN))
        )

        return cock.cut(pivot).cut(bearing)

class Frame(Shapes):
    FRAME_CLEARANCE = 3

    POST_SIZE = 10
    POST_TENON = 6

    RAIL_WIDTH = 6
    RAIL_HEIGHT = 8

    FOOT_SIZE = 6
    FOOT_HEIGHT = 6

    FINIAL_HEIGHT = 10

    BAR_WIDTH = 12
    BAR_TENON = 4
    BAR_THICKNESS = 6
    BAR_TENON_THICKNESS = 3

    def __init__(self, clock):
        self.clock = clock

        self.z_bottom_top = self.FOOT_HEIGHT + self.RAIL_HEIGHT

    def layer(self, top):
        clock = self.clock

        z = clock.z_top_bottom if top else self.FOOT_HEIGHT

        span_x = clock.x_post*2
        span_y = clock.y_back_bar - clock.y_front_bar
        center_y = (clock.y_back_bar + clock.y_front_bar)/2

        layer = (
            self.block(span_x, self.RAIL_WIDTH, self.RAIL_HEIGHT).translate((0, clock.y_front_bar, 0))
            .union(self.block(span_x, self.RAIL_WIDTH, self.RAIL_HEIGHT).translate((0, clock.y_back_bar, 0)))
        )

        for x in (-clock.x_post, clock.x_post):
            layer = layer.union(self.block(self.RAIL_WIDTH, span_y, self.RAIL_HEIGHT).translate((x, center_y, 0)))

            for y in clock.y_posts:
                layer = layer.union(self.block(self.POST_SIZE, self.POST_SIZE, self.RAIL_HEIGHT).translate((x, y, 0)))

                if top:
                    finial = (
                        cq.Workplane('XY')
                        .rect(self.POST_SIZE, self.POST_SIZE)
                        .workplane(offset=self.FINIAL_HEIGHT)
                        .rect(1, 1)
                        .loft()
                        .translate((x, y, self.RAIL_HEIGHT))
                    )
                else:
                    finial = (
                        cq.Workplane('XY')
                        .rect(self.FOOT_SIZE, self.FOOT_SIZE)
                        .workplane(offset=self.FOOT_HEIGHT)
                        .rect(self.POST_SIZE, self.POST_SIZE)
                        .loft()
                        .translate((x, y, -self.FOOT_HEIGHT))
                    )

                layer = layer.union(finial)

        mortise_z = -self.CUT_MARGIN if top else self.RAIL_HEIGHT - self.TENON_DEPTH - self.JOINT_CLEARANCE

        for x in (-clock.x_post, clock.x_post):
            for y in clock.y_posts:
                layer = layer.cut(self.mortise(self.POST_TENON, self.POST_TENON, self.TENON_DEPTH).translate((x, y, mortise_z)))

        for y in clock.y_posts:
            layer = layer.cut(
                self.mortise(self.BAR_WIDTH - self.BAR_TENON, self.BAR_TENON_THICKNESS, self.TENON_DEPTH)
                .translate((0, y, mortise_z))
            )

        return layer.translate((0, 0, z))

    def post(self, front):
        clock = self.clock

        post = self.tenoned(self.POST_SIZE, self.POST_SIZE, clock.post_length, self.POST_TENON, self.POST_TENON)

        if front:
            tenon = clock.dial.DIAL_STANDOFF - 2

            post = post.cut(
                self.mortise(tenon, tenon, self.TENON_DEPTH)
                .rotate((0, 0, 0), (1, 0, 0), -90)
                .translate((0, -self.POST_SIZE/2 - self.CUT_MARGIN, clock.z_dial - self.z_bottom_top))
            )

        return post

    def bearing_bar(self, back):
        clock = self.clock

        bar = self.tenoned(
            self.BAR_WIDTH,
            self.BAR_THICKNESS,
            clock.post_length,
            self.BAR_WIDTH - self.BAR_TENON,
            self.BAR_TENON_THICKNESS
        )

        hole = (
            cq.Workplane('XZ')
            .circle(self.ARBOR_FREE_DIAMETER/2)
            .extrude(self.BAR_THICKNESS/2 + self.CUT_MARGIN, both=True)
        )

        for z in (clock.z_great, clock.z_second, clock.z_crown):
            bar = bar.cut(hole.translate((0, 0, z - self.z_bottom_top)))

        if back:
            escapement = clock.escapement

            for z in escapement.cock_tenon_heights():
                bar = bar.cut(
                    self.mortise(escapement.COCK_TENON_WIDTH, escapement.COCK_TENON_HEIGHT, self.TENON_DEPTH)
                    .rotate((0, 0, 0), (1, 0, 0), 90)
                    .translate((0, self.BAR_THICKNESS/2 + self.CUT_MARGIN, z - self.z_bottom_top))
                )

        return bar

    def assembled_posts(self):
        clock = self.clock

        return [
            self.post(front).translate((x, y, self.z_bottom_top))
            for x in (-clock.x_post, clock.x_post)
            for front, y in zip((True, False), clock.y_posts)
        ]

    def assembled_bars(self):
        clock = self.clock

        return [
            self.bearing_bar(False).translate((0, clock.y_front_bar, self.z_bottom_top)),
            self.bearing_bar(True).translate((0, clock.y_back_bar, self.z_bottom_top))
        ]

class Dial(Shapes):
    DIAL_GAP = 1
    DIAL_RADIUS = 62
    DIAL_THICKNESS = 2.4
    DIAL_LUG_WIDTH = 12
    DIAL_LUG_OVERLAP = 4
    DIAL_OPENING_RADIUS = 38
    DIAL_STANDOFF = 6
    DIAL_FONT = 'Garamond'
    DIAL_RING_RADII = (43.5, 60)
    DIAL_RING_WIDTH = 1.2
    DIAL_NUMERAL_SIZE = 12
    DIAL_NUMERAL_RADIUS = 51
    DIAL_DOT_DIAMETER = 2
    DIAL_ENGRAVE_DEPTH = 0.6
    DIAL_NUMERALS = ('XII', 'I', 'II', 'III', 'IIII', 'V', 'VI', 'VII', 'VIII', 'IX', 'X', 'XI')

    HAND_GAP = 1
    HAND_FIT = 0.1
    HAND_TAIL = 14
    HAND_WIDTH = 6
    HAND_LENGTH = 54
    HAND_HUB_WALL = 2.5
    HAND_THICKNESS = 2

    def __init__(self, clock):
        self.clock = clock

        self.pipe_radius = self.ARBOR_FREE_DIAMETER/2 + self.PIPE_WALL

        assert (
            self.DIAL_OPENING_RADIUS < self.DIAL_RING_RADII[0] - self.DIAL_RING_WIDTH
        ), 'the dial opening would cut the inner engraved ring'

    def plate(self):
        clock = self.clock

        thickness = self.DIAL_THICKNESS

        lug_start = self.DIAL_RADIUS - self.DIAL_LUG_OVERLAP
        lug_length = clock.x_post + self.DIAL_LUG_WIDTH/2 - lug_start

        plate = self.ring(self.DIAL_RADIUS, self.DIAL_OPENING_RADIUS, thickness)

        for side in (-1, 1):
            plate = plate.union(
                self.block(lug_length, self.DIAL_LUG_WIDTH, thickness)
                .translate((side*(lug_start + lug_length/2), 0, 0))
            )

        lug_hole = self.mortise(self.DIAL_STANDOFF - 2, self.DIAL_STANDOFF - 2, thickness).translate((0, 0, -self.CUT_MARGIN))

        for side in (-1, 1):
            plate = plate.cut(lug_hole.translate((side*clock.x_post, 0, 0)))

        depth = self.DIAL_ENGRAVE_DEPTH
        engraving_z = thickness - depth

        for radius in self.DIAL_RING_RADII:
            plate = plate.cut(
                self.ring(radius + self.DIAL_RING_WIDTH/2, radius - self.DIAL_RING_WIDTH/2, depth + self.CUT_MARGIN)
                .translate((0, 0, engraving_z))
            )

        for hour, numeral in enumerate(self.DIAL_NUMERALS):
            angle = 90 - 30*hour

            x, y = self.polar(self.DIAL_NUMERAL_RADIUS, math.radians(angle))

            text = (
                cq.Workplane('XY')
                .transformed(offset=(x, y, engraving_z), rotate=(0, 0, angle - 90))
                .text(numeral, self.DIAL_NUMERAL_SIZE, depth + self.CUT_MARGIN, combine=False, font=self.DIAL_FONT, halign='center', valign='center')
            )

            plate = plate.cut(text)

            dot = (
                self.cylinder(self.DIAL_DOT_DIAMETER/2, depth + self.CUT_MARGIN)
                .translate((*self.polar(self.DIAL_NUMERAL_RADIUS, math.radians(angle - 15)), engraving_z))
            )

            plate = plate.cut(dot)

        return plate

    def dial_wheel(self):
        clock = self.clock
        gearing = clock.gearing

        wheel = gearing.wheel(hub_radius=self.pipe_radius + 2, bore=self.ARBOR_FREE_DIAMETER)

        pipe = self.ring(self.pipe_radius, self.ARBOR_FREE_DIAMETER/2, clock.pipe_length)

        return wheel.union(pipe.translate((0, 0, gearing.WHEEL_THICKNESS)))

    def standoff(self):
        clock = self.clock

        tenon = self.DIAL_STANDOFF - 2

        length = clock.y_post_front - clock.y_dial_back

        return (
            self.block(self.DIAL_STANDOFF, self.DIAL_STANDOFF, length)
            .union(self.block(tenon, tenon, self.TENON_DEPTH).translate((0, 0, length)))
            .union(self.block(tenon, tenon, self.DIAL_THICKNESS).translate((0, 0, -self.DIAL_THICKNESS)))
        )

    def hand(self):
        w = self.HAND_WIDTH
        L = self.HAND_LENGTH

        side = [
            (w, L - 2.4*w),
            (0.35*w, L - 4*w),
            (0.35*w, 0),
            (0.6*w, -self.HAND_TAIL + w),
            (0.6*w, -self.HAND_TAIL)
        ]

        points = [(0, L)] + side + [(-x, y) for x, y in reversed(side)]

        hand = (
            cq.Workplane('XY')
            .polyline(points)
            .close()
            .extrude(self.HAND_THICKNESS)
            .union(self.cylinder(self.pipe_radius + self.HAND_HUB_WALL, self.HAND_THICKNESS))
        )

        return self.bore(hand, self.pipe_radius*2 - self.HAND_FIT, self.HAND_THICKNESS)

    def assembled_standoffs(self):
        clock = self.clock

        return [
            self.standoff()
            .rotate((0, 0, 0), (1, 0, 0), -90)
            .translate((side*clock.x_post, clock.y_dial_back, clock.z_dial))
            for side in (-1, 1)
        ]

class Base(Shapes):
    BASE_WIDTH = 170
    BASE_LENGTH = 248
    BASE_MARGIN = 10
    BASE_THICKNESS = 6
    BASE_MIN_SUPPORT = 120

    SOCKET_DEPTH = 3

    SLOT_WIDTH = 8
    SLOT_MARGIN = 3

    STOP_HEIGHT = 10
    STOP_THICKNESS = 4

    WEIGHT_CLEARANCE = 5

    def __init__(self, clock):
        self.clock = clock

    def edge(self):
        clock = self.clock

        return clock.y_barrel + clock.gearing.WEIGHT_DIAMETER/2 + self.WEIGHT_CLEARANCE

    def plate(self):
        clock = self.clock
        gearing = clock.gearing
        frame = clock.frame

        y_start = clock.y_post_front - self.BASE_MARGIN
        y_edge = self.edge()

        assert self.BASE_WIDTH/2 > clock.x_post + frame.POST_SIZE/2, 'the base is narrower than the frame'
        assert y_start + self.BASE_LENGTH - y_edge >= self.BASE_MIN_SUPPORT, 'too little of the base rests on the furniture'

        plate = (
            self.block(self.BASE_WIDTH, self.BASE_LENGTH, self.BASE_THICKNESS)
            .translate((0, y_start + self.BASE_LENGTH/2, -self.BASE_THICKNESS))
        )

        stop = (
            self.block(self.BASE_WIDTH, self.STOP_THICKNESS, self.STOP_HEIGHT)
            .translate((0, y_edge + self.STOP_THICKNESS/2, -self.BASE_THICKNESS - self.STOP_HEIGHT))
        )

        plate = plate.union(stop)

        socket = self.mortise(frame.FOOT_SIZE, frame.FOOT_SIZE, self.SOCKET_DEPTH).translate((0, 0, -self.SOCKET_DEPTH - self.JOINT_CLEARANCE))

        for x in (-clock.x_post, clock.x_post):
            for y in clock.y_posts:
                plate = plate.cut(socket.translate((x, y, 0)))

        slot_length = gearing.DRUM_LENGTH + self.SLOT_MARGIN*2

        slot = (
            cq.Workplane('XY')
            .slot2D(slot_length, self.SLOT_WIDTH, 90)
            .extrude(self.BASE_THICKNESS + self.CUT_MARGIN*2)
            .translate((-gearing.drum_radius, clock.y_barrel, -self.BASE_THICKNESS - self.CUT_MARGIN))
        )

        return plate.cut(slot)

class VergeClock(Shapes):
    PRINT_GAP = 3
    PLATE_GAP = 20
    PLATE_SIZE = 256

    HOUR_HAND_PERIOD = 12*60

    WEIGHT_DROP = 1000
    WEIGHT_HANG = 40

    DISPLAY_HOUR = 10
    DISPLAY_NOTCH = 3
    DISPLAY_ROTATION = 90
    DISPLAY_CROWN_PHASE = 12.6
    DISPLAY_VERGE_ANGLE = -10

    def __init__(self):
        self.gearing = Gearing()
        self.escapement = Escapement(self)
        self.frame = Frame(self)
        self.dial = Dial(self)
        self.base = Base(self)

        gearing = self.gearing
        escapement = self.escapement
        frame = self.frame
        dial = self.dial

        lantern = gearing.lantern_length
        wheel = gearing.WHEEL_THICKNESS
        bar = frame.BAR_THICKNESS

        self.great_period = self.HOUR_HAND_PERIOD/gearing.ratio
        self.crown_period = self.great_period*60/gearing.ratio**2
        self.beat = self.crown_period/(2*escapement.CROWN_TEETH)
        self.run_time = self.WEIGHT_DROP/(math.pi*gearing.DRUM_DIAMETER)*self.great_period/60

        self.y_crown_pinion = self.ENDSHAKE + lantern/2
        self.y_second_wheel = self.y_crown_pinion
        self.y_second_pinion = self.y_second_wheel + wheel/2 + self.ENDSHAKE + lantern/2
        self.y_great_wheel = self.y_second_pinion

        self.second_boss = self.y_second_wheel - wheel/2 - self.ENDSHAKE

        self.y_drum = self.y_great_wheel + wheel/2 + gearing.DRUM_GAP
        self.y_barrel = self.y_drum + gearing.drum_barrel_center

        self.frame_depth = self.y_drum + gearing.drum_length + self.ENDSHAKE

        self.second_spacer = self.frame_depth - self.ENDSHAKE - (self.y_second_pinion + lantern/2)

        self.y_front_bar = -bar/2
        self.y_back_bar = self.frame_depth + bar/2
        self.y_back_face = self.frame_depth + bar
        self.y_posts = (self.y_front_bar, self.y_back_bar)
        self.y_post_front = self.y_front_bar - frame.POST_SIZE/2
        self.y_post_back = self.y_back_bar + frame.POST_SIZE/2

        self.y_crown_disc = self.y_back_face + self.ENDSHAKE
        self.y_verge = self.y_crown_disc + escapement.crown_depth + escapement.VERGE_OFFSET
        self.y_spine = self.y_verge + escapement.COCK_REACH

        self.y_motion_pinion = -bar - self.ENDSHAKE - lantern/2
        self.y_dial_wheel = self.y_motion_pinion

        self.dial_spacer = -bar - (self.y_dial_wheel + wheel/2) - self.ENDSHAKE

        self.y_dial_back = -bar - self.ENDSHAKE - lantern - dial.DIAL_GAP
        self.y_dial_front = self.y_dial_back - dial.DIAL_THICKNESS
        self.y_hand_back = self.y_dial_front - dial.HAND_GAP
        self.y_hand_front = self.y_hand_back - dial.HAND_THICKNESS

        self.pipe_length = (self.y_dial_wheel - wheel/2) - self.y_hand_front

        self.x_post = gearing.wheel_outer + frame.FRAME_CLEARANCE + frame.POST_SIZE/2

        self.z_great = frame.z_bottom_top + max(gearing.wheel_outer, gearing.drum_flange_radius) + frame.FRAME_CLEARANCE
        self.z_second = self.z_great + gearing.center_distance
        self.z_crown = self.z_second + gearing.center_distance
        self.z_dial = self.z_second

        self.z_top_bottom = max(
            self.z_crown + gearing.lantern_disc_radius,
            self.z_second + gearing.wheel_outer
        ) + frame.FRAME_CLEARANCE
        self.z_top_top = self.z_top_bottom + frame.RAIL_HEIGHT
        self.z_finial = self.z_top_top + frame.FINIAL_HEIGHT

        self.post_length = self.z_top_bottom - frame.z_bottom_top

        self.z_upper_pallet = self.z_crown + escapement.crown_radius
        self.z_lower_pallet = self.z_crown - escapement.crown_radius

        self.z_cock_base_top = self.z_lower_pallet - escapement.pallet_height/2 - escapement.COCK_CLEARANCE
        self.z_cock_base = self.z_cock_base_top - escapement.COCK_BASE_HEIGHT

        assert self.z_cock_base > self.z_second + self.ARBOR_FREE_DIAMETER/2 + 1, 'the verge cock would cut the second arbor hole'

        self.z_foliot = max(
            self.z_finial,
            self.z_crown + escapement.crown_outer,
            self.z_upper_pallet + escapement.pallet_height/2
        ) + escapement.FOLIOT_CLEARANCE

        self.z_cock_arm = self.z_foliot + escapement.FOLIOT_HUB_HEIGHT + escapement.COCK_CLEARANCE
        self.z_cock_top = self.z_cock_arm + escapement.COCK_ARM_HEIGHT

        self.z_verge_bottom = self.z_cock_base_top - escapement.COCK_PIVOT_DEPTH
        self.z_verge_top = self.z_cock_top + 2

        self.arbor_lengths = {
            'great': self.y_back_face - (self.y_motion_pinion - lantern/2),
            'second': self.y_back_face - self.y_hand_front,
            'crown': self.y_crown_disc + escapement.crown_depth - 1 + bar,
            'verge': self.z_verge_top - self.z_verge_bottom
        }

    def place(self, shape, y, z, facing=1, angle=0):
        shape = shape.rotate((0, 0, 0), (0, 0, 1), angle).rotate((0, 0, 0), (1, 0, 0), -90*facing)

        return shape.translate((0, y, z))

    def local_angle(self, dx, dz, facing):
        return math.degrees(math.atan2(-dz if facing == 1 else dz, dx))

    def arbor(self, length):
        return self.cylinder(self.ARBOR_DIAMETER/2, length)

    def train(self):
        gearing = self.gearing

        lantern = gearing.lantern_length
        wheel = gearing.WHEEL_THICKNESS

        up = self.local_angle(0, 1, 1)
        down = self.local_angle(0, -1, 1)

        half_tooth = 180/gearing.WHEEL_TEETH
        ratchet_phase = math.degrees(gearing.PAWL_THICKNESS/gearing.ratchet_root)

        brass = [
            self.place(gearing.great_wheel(), self.y_great_wheel - wheel/2, self.z_great, 1, up + half_tooth),
            self.place(gearing.second_wheel(self.second_boss), self.y_second_wheel + wheel/2, self.z_second, -1, self.local_angle(0, 1, -1) + half_tooth),
            self.place(self.dial.dial_wheel(), self.y_dial_wheel + wheel/2, self.z_dial, -1, self.local_angle(0, -1, -1) + half_tooth),
            self.place(self.escapement.crown_wheel(), self.y_crown_disc, self.z_crown, 1, self.DISPLAY_CROWN_PHASE),
            self.place(gearing.assembled_lantern(), self.y_second_pinion - lantern/2, self.z_second, 1, down),
            self.place(gearing.assembled_lantern(), self.y_crown_pinion - lantern/2, self.z_crown, 1, down),
            self.place(gearing.assembled_lantern(), self.y_motion_pinion - lantern/2, self.z_great, 1, up)
        ]

        iron = [
            self.place(gearing.drum(), self.y_drum, self.z_great, 1, up + half_tooth + ratchet_phase),
            self.place(self.spacer(self.second_spacer), self.y_second_pinion + lantern/2 + self.second_spacer, self.z_second, -1),
            self.place(self.spacer(self.dial_spacer), -self.frame.BAR_THICKNESS, self.z_dial, -1)
        ]

        return brass, iron

    def regulator(self):
        escapement = self.escapement

        spread = escapement.VERGE_PALLET_ANGLE/2

        pallets = [
            escapement.pallet()
            .rotate((0, 0, 0), (0, 0, 1), -90 + side*spread)
            .translate((0, self.y_verge, z - escapement.pallet_height/2))
            for side, z in ((-1, self.z_upper_pallet), (1, self.z_lower_pallet))
        ]

        foliot = escapement.foliot().translate((0, self.y_verge, self.z_foliot))

        notch = escapement.foliot_notches[min(self.DISPLAY_NOTCH, len(escapement.foliot_notches) - 1)]

        weights = [
            escapement.regulating_weight().translate((side*notch, self.y_verge, self.z_foliot - escapement.REGULATOR_CLEARANCE))
            for side in (-1, 1)
        ]

        verge = [
            shape.rotate((0, self.y_verge, 0), (0, self.y_verge, 1), self.DISPLAY_VERGE_ANGLE)
            for shape in pallets + [foliot] + weights
        ]

        return verge + [escapement.verge_cock()]

    def view(self, shapes):
        if not isinstance(shapes, (list, tuple)):
            return self.view([shapes])[0]

        return [shape.rotate((0, 0, 0), (0, 0, 1), self.DISPLAY_ROTATION) for shape in shapes]

    def assembled_dial(self):
        return (
            self.place(self.dial.plate(), self.y_dial_back, self.z_dial, -1),
            self.place(self.dial.hand(), self.y_hand_back, self.z_dial, -1, -30*self.DISPLAY_HOUR)
        )

    def arbors(self):
        lengths = self.arbor_lengths

        return [
            self.place(self.arbor(lengths['great']), self.y_back_face, self.z_great, -1),
            self.place(self.arbor(lengths['second']), self.y_back_face, self.z_second, -1),
            self.place(self.arbor(lengths['crown']), -self.frame.BAR_THICKNESS, self.z_crown, 1),
            self.arbor(lengths['verge']).translate((0, self.y_verge, self.z_verge_bottom))
        ]

    def assembled_weight(self):
        gearing = self.gearing

        return gearing.weight().translate((-gearing.drum_radius, self.y_barrel, -self.WEIGHT_HANG - gearing.WEIGHT_HEIGHT))

    def print_pieces(self):
        gearing = self.gearing
        escapement = self.escapement
        frame = self.frame
        dial = self.dial

        flip = ((0, 0, 0), (1, 0, 0), 180)
        lay_y = ((0, 0, 0), (0, 1, 0), 90)
        lay_x = ((0, 0, 0), (1, 0, 0), 90)

        pieces = (
            [frame.layer(False), frame.layer(True)]
            + [frame.post(front).rotate(*lay_y) for front in (True, True, False, False)]
            + [frame.bearing_bar(back).rotate(*lay_x) for back in (False, True)]
            + [escapement.verge_cock().rotate(*lay_y)]
            + [gearing.great_wheel(), gearing.second_wheel(self.second_boss), dial.dial_wheel(), escapement.crown_wheel()]
            + [gearing.drum().rotate(*flip)]
            + [gearing.lantern() for _ in range(3)]
            + [gearing.lantern_cap() for _ in range(3)]
            + [escapement.pallet() for _ in range(2)]
            + [escapement.foliot()]
            + [escapement.regulating_weight().rotate(*flip) for _ in range(2)]
            + [dial.plate(), dial.hand()]
            + [dial.standoff().rotate(*lay_y) for _ in range(2)]
            + [self.spacer(self.second_spacer), self.spacer(self.dial_spacer)]
            + [gearing.weight()]
            + [self.base.plate().rotate(*flip)]
        )

        pieces.sort(key=lambda piece: -piece.val().BoundingBox().ylen)

        placed = []

        plate = x = y = row_height = 0

        for piece in pieces:
            box = piece.val().BoundingBox()

            if x > 0 and x + box.xlen > self.PLATE_SIZE:
                x = 0
                y += row_height + self.PRINT_GAP
                row_height = 0

            if y > 0 and y + box.ylen > self.PLATE_SIZE:
                plate += 1
                x = y = row_height = 0

            offset_x = plate*(self.PLATE_SIZE + self.PLATE_GAP)

            placed.append(piece.val().moved(cq.Location(cq.Vector(offset_x + x - box.xmin, y - box.ymin, -box.zmin))))

            x += box.xlen + self.PRINT_GAP
            row_height = max(row_height, box.ylen)

        return placed

    def summary(self):
        lines = [
            f'great wheel turn: {self.great_period:.0f} min',
            f'crown wheel turn: {self.crown_period:.1f} s',
            f'foliot beat: {self.beat:.2f} s',
            f'run time on {self.WEIGHT_DROP} mm drop: {self.run_time:.1f} h',
            f'crown wheel radius: {self.escapement.crown_radius:.1f} mm',
            f'frame: {self.x_post*2 + self.frame.POST_SIZE:.0f} x {self.y_post_back - self.y_post_front:.0f} x {self.z_finial:.0f} mm'
        ] + [
            f'{name} arbor: {length:.1f} mm'
            for name, length in self.arbor_lengths.items()
        ]

        return '\n'.join(lines)

IRON = 'hsl(0, 0%, 25%)'
BRASS = 'hsl(45, 65%, 50%)'
STEEL = 'hsl(210, 10%, 70%)'
DIAL = 'hsl(0, 0%, 100%)'
WOOD = 'hsl(30, 40%, 45%)'

PRINT_LAYOUT = False

clock = VergeClock()

print(clock.summary())

if PRINT_LAYOUT:
    show_object(clock.print_pieces(), BRASS)
else:
    brass, iron = clock.train()
    dial, hand = clock.assembled_dial()
    weight = clock.assembled_weight()

    show_object(clock.view([clock.frame.layer(False), clock.frame.layer(True)]), IRON)
    show_object(clock.view(clock.frame.assembled_posts()), IRON)
    show_object(clock.view(clock.frame.assembled_bars()), IRON)
    show_object(clock.view(brass), BRASS)
    show_object(clock.view(iron), IRON)
    show_object(clock.view(clock.arbors()), STEEL)
    show_object(clock.view(clock.regulator()), IRON)
    show_object(clock.view(clock.dial.assembled_standoffs()), IRON)
    show_object(clock.view(dial), DIAL)
    show_object(clock.view(hand), IRON)
    show_object(clock.view(weight), IRON)
    show_object(clock.view(clock.base.plate()), WOOD, 0.5)
