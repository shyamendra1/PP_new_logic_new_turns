from .geodesy import Geodesy
import numpy as np

from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan, ceil

class GenerateTurn:

    def __init__(self):
        self.geo = Geodesy() 

    def flatturn(
        self,
        gcp_1,
        gcp_2,
        turning_radius,
        way,
        track_bearing=None,
        return_length=False
    ):
        endpoint_bearing = self.geo.angle(gcp_1, gcp_2)[0]

        if track_bearing is None:
            raise ValueError(
                "The current tractor travel bearing is required."
            )

        approach_bearing = track_bearing % 360

        side_sign = sin(
            radians(endpoint_bearing - approach_bearing)
        )

        side = 1 if side_sign >= 0 else -1

        center_bearing = (
            approach_bearing + side * 90
        ) % 360

        def radius_arc(center, radius, start, end, direction):
            start_angle = self.geo.angle(center, start)[0]
            end_angle = self.geo.angle(center, end)[0]
            
            if direction > 0:
                angle_delta = (end_angle - start_angle) % 360
            else:
                angle_delta = -((start_angle - end_angle) % 360)

            steps = max(4, int(abs(angle_delta) / 5) + 1)
            points = [start]
            for index in range(1, steps):
                angle = start_angle + angle_delta * index / steps
                points.append(self.geo.points(center, radius, angle))
            points.append(end)
            return points

        # The two tangent-circle centers face each other: F is offset from A
        # toward the next track and G is offset from C in the opposite way.
        c1 = self.geo.points(gcp_1, turning_radius, center_bearing)
        c2 = self.geo.points(gcp_2, turning_radius, center_bearing + 180)
        # For equal-radius circles, the external common tangent is parallel
        # to the line joining their centers. H and I are the two tangent
        # points on that line, so the middle segment is perpendicular to both
        # radii instead of forming a kink at either arc.
        center_line = self.geo.angle(c1, c2)[0]
        tangent_candidates = []
        for offset in (90, -90):
            radius_bearing = center_line + offset
            H_candidate = self.geo.points(c1, turning_radius, radius_bearing)
            I_candidate = self.geo.points(c2, turning_radius, radius_bearing)
            tangent_candidates.append((H_candidate, I_candidate, radius_bearing))

        def bearing_error(actual, expected):
            return abs((actual - expected + 180) % 360 - 180)

        tangent_scores = []
        for H_candidate, I_candidate, radius_bearing in tangent_candidates:
            middle_bearing = self.geo.angle(H_candidate, I_candidate)[0]
            arc_tangent = radius_bearing + side * 90
            tangent_scores.append(bearing_error(middle_bearing, arc_tangent))

        
        H, I, _ = tangent_candidates[0 if tangent_scores[0] <= tangent_scores[1] else 1]

        def arc_angle(center, start, end, direction):
            start_angle = self.geo.angle(center, start)[0]
            end_angle = self.geo.angle(center, end)[0]

            if direction > 0:
                delta = (end_angle - start_angle) % 360
            else:
                delta = (start_angle - end_angle) % 360

            return radians(delta)


        theta1 = arc_angle(c1, gcp_1, H, side)
        theta2 = arc_angle(c2, I, gcp_2, side)

        arc1_length = turning_radius * theta1
        arc2_length = turning_radius * theta2

        straight_length = self.geo.distancebet(H, I)

        total_turn_length = (
            arc1_length
            + straight_length
            + arc2_length
        )

        entry_arc = radius_arc(c1, turning_radius, gcp_1, H, side)
        exit_arc = radius_arc(c2, turning_radius, I, gcp_2, side)
        points = entry_arc + [I] + exit_arc[1:]

        if way != 1:
            return list(reversed(points))

        if return_length:
            return points, total_turn_length
        
        return points

    @staticmethod
    def _track_endpoints(track):
        """
        Normalize a coverage track to [start, end].
        """
        if track is None or len(track) < 2:
            return None
        return [list(track[0]), list(track[-1])]


    def bulb_turn(self, gcp_1, gcp_2, turning_radius,
                  track_bearing=None, return_length=False):
        turn = []
        bear, coef = self.geo.angle(gcp_1, gcp_2)
        w = self.geo.distancebet(gcp_1, gcp_2)
        dist = turning_radius
        q = (2 * dist + w) / (4 * dist)

        try:
            al = acos(q)
            alpha = degrees(al)
            new_center, new_center2 = self.center_circle(gcp_1, gcp_2, bear, dist)
            centerofcircle = self.arcfirst(new_center, bear + alpha, dist * 2)

            a = np.linspace(0, alpha, 2)[1:]
            for angle in a:
                newgcp = self.arcfirst(new_center, bear + angle, dist)
                turn.append(newgcp[-1])

            angle1 = bear - alpha
            angle3 = 180 + (alpha + bear)
            h = np.linspace(angle1, angle3,10)
            h = [h[1], h[3]]
            for angle in reversed(h):
                circle = self.arcfirst(centerofcircle, angle, dist)
                turn.append(circle[-1])

            for angle in reversed(a):
                newgcp2 = self.arcfirst(new_center2, bear + (180 - angle), dist)
                turn.append(newgcp2[-1])

            length = dist * (pi + 4 * al)
        except:
            pass
        return (turn, length) if return_length else turn

    def center_circle(self,gcp_1, gcp_2, beta, radius):
        plot_pt=[]
        plot_pt2=[]
        center=[]
        center1=[]
        dist=radius
        
        if beta>=0:
            final_bearing = (beta+180)
            beta1=beta
        else:
            mid_angle=360+beta
            final_bearing = mid_angle+180
            beta1=360+beta
            
        earth_radius = 6378100

        angular_dist = dist/earth_radius
        
        new_lat = degrees(asin(sin(radians(gcp_1[0])) * cos(angular_dist) + cos(radians(gcp_1[0]))*sin(angular_dist)*cos(radians(final_bearing))))
        new_long = gcp_1[1] + degrees(atan2(sin(radians(final_bearing))*sin(angular_dist)*cos(radians(gcp_1[0])),cos(angular_dist)-sin(radians(gcp_1[0]))*sin(radians(new_lat))))
       
        plot_pt.append([new_lat, new_long])

     
        
        new_lat2 = degrees(asin(sin(radians(gcp_2[0])) * cos(angular_dist) + cos(radians(gcp_2[0]))*sin(angular_dist)*cos(radians(beta1))))
        new_long2 = gcp_2[1] + degrees(atan2(sin(radians(beta1))*sin(angular_dist)*cos(radians(gcp_2[0])),cos(angular_dist)-sin(radians(gcp_2[0]))*sin(radians(new_lat2))))
        
        plot_pt2.append([new_lat2, new_long2])
        
        
        return plot_pt, plot_pt2
        
    def arcfirst(self,new_center, final_bearing, radius):
        plot_pt=[]
        dist=radius
        
        earth_radius=6378100
        angular_dist=dist/earth_radius
        
        A_lat=degrees(asin(sin(radians(new_center[0][0])) * cos(angular_dist) + cos(radians(new_center[0][0]))*sin(angular_dist)*cos(radians(final_bearing))))    
        A_long= new_center[0][1] + degrees(atan2(sin(radians(final_bearing))*sin(angular_dist)*cos(radians(new_center[0][0])),cos(angular_dist)-sin(radians(new_center[0][0]))*sin(radians(A_lat))))
        plot_pt.append([A_lat,A_long])
        
        return plot_pt

    def generate_turns(
        self,
        tracks,
        application_width,
        turning_radius,
        tractor_wheelbase
    ):

        oriented_tracks = [self._track_endpoints(track) for track in tracks]

        final_track = []

        for i, current_track in enumerate(oriented_tracks):
            current_entry = current_track[0]
            current_exit = current_track[1]

            final_track.append(current_track)

            if i >= len(oriented_tracks) - 1:
                continue

            next_track = oriented_tracks[i + 1]
            next_entry = next_track[0]

            current_travel_bearing = self.geo.angle(
                current_entry,
                current_exit
            )[0]

            try:

                w = self.geo.distancebet(current_exit, next_entry)
                R = turning_radius

                if w <= 2 * R:
                    turn = self.bulb_turn(
                        current_exit, next_entry, R, current_travel_bearing
                    )
                elif w >= 4 * R:
                    turn = self.flatturn(
                        current_exit, next_entry, R, 1, current_travel_bearing
                    )
                else:
                    raise ValueError()
                if turn:
                    final_track.append(turn[1:])
            except Exception as exc:
                print(
                    f"Turn generation failed between tracks "
                    f"{i} and {i + 1}: {exc}"
                )

        #print(final_track)
        flat_track = []

        for segment in final_track:
            if not segment:
                continue

            flat_track.extend(segment)

        return flat_track
 