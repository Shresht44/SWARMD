"""Draws the swarm. Reads public state only and changes nothing."""
from typing import NamedTuple, Optional

import pygame

from mission import COVER_CELL, area_m2, drones_for_area


class View(NamedTuple):
    """What the person at the keyboard is doing."""
    area_edit_mode: bool
    survey_area: Optional[pygame.Rect]
    partition_preview: bool
    drag_start: Optional[pygame.math.Vector2]
    drag_current: Optional[pygame.math.Vector2]


def draw(screen, font, swarm, view):
    area_edit_mode, survey_area, partition_preview, drag_start, drag_current = view
    drones = swarm.drones
    waypoint_mode = swarm.in_mission

    screen.fill((15, 18, 28))
    for drone in drones:                    # docking station pads
        pygame.draw.rect(screen, (90, 90, 70), (drone.pad.x - 10, drone.pad.y - 10, 20, 20), 1)
    if swarm.survey_mission and survey_area is not None:
        for i, j in swarm.mission.covered:
            screen.fill((30, 70, 55), (swarm.mission.area.left + i * COVER_CELL,
                                       swarm.mission.area.top + j * COVER_CELL,
                                       COVER_CELL, COVER_CELL))

    # Survey geometry is a planning overlay only at this milestone.
    # The existing waypoint mission and flight controller are unchanged.
    if survey_area is not None:
        pygame.draw.rect(screen, (80, 190, 220), survey_area, 2)
        if partition_preview:
            count = drones_for_area(survey_area, sum(d.alive for d in drones))
            strip_w = survey_area.width / count
            for i in range(count):
                x = round(survey_area.left + i * strip_w)
                strip = pygame.Rect(x, survey_area.top,
                                    max(1, round(strip_w)), survey_area.height)
                pygame.draw.rect(screen, (65, 115, 145), strip, 1)
                label = font.render(str(i + 1), True, (175, 210, 225))
                screen.blit(label, (strip.centerx - label.get_width() // 2,
                                    survey_area.top + 6))
    if drag_start is not None and drag_current is not None:
        preview = pygame.Rect(round(min(drag_start.x, drag_current.x)),
                              round(min(drag_start.y, drag_current.y)),
                              round(abs(drag_current.x - drag_start.x)),
                              round(abs(drag_current.y - drag_start.y)))
        pygame.draw.rect(screen, (255, 220, 100), preview, 2)

    if waypoint_mode:
        # Draw the immutable complete route. Completed markers remain
        # visible; only their colour changes as progress is made.
        for drone in drones:
            if len(drone.route) > 1:
                pygame.draw.lines(screen, (65, 85, 115), False, drone.route, 1)
            for index, point in enumerate(drone.route):
                if index < drone.waypoint_index:
                    colour = (75, 185, 125)
                elif index == drone.waypoint_index and not drone.navigation_complete:
                    colour = (255, 210, 90)
                else:
                    colour = (100, 115, 145)
                pygame.draw.circle(screen, colour, (round(point.x), round(point.y)), 5, 1)

    for drone in swarm.flying:
        for neighbour_id in drone.memory:
            pygame.draw.line(screen, (45, 60, 90), drone.pos,
                             drones[neighbour_id].pos)

    for drone in drones:
        if not drone.alive:                  # wreck: a red cross
            x, y = drone.pos
            for dx in (-6, 6):
                pygame.draw.line(screen, (230, 80, 80),
                                 (x - dx, y - 6), (x + dx, y + 6), 3)
            continue
        if waypoint_mode and not drone.route:
            colour = (90, 90, 100)          # landed, not deployed
        elif waypoint_mode and drone.navigation_complete:
            colour = (110, 235, 160)
        else:
            colour = (90, 200, 255)
        pygame.draw.circle(screen, colour,
                           (round(drone.pos.x), round(drone.pos.y)), 7)
        endpoint = drone.pos + drone.vel * 0.15
        pygame.draw.line(screen, (255, 255, 255), drone.pos, endpoint, 2)

    if not waypoint_mode:
        pygame.draw.circle(screen, (255, 90, 90), swarm.target, 8, 2)

    if waypoint_mode:
        flying = swarm.flying
        completed = sum(drone.navigation_complete for drone in flying)
        mission_name = "Survey" if swarm.survey_mission else "Waypoint"
        progress = f"{completed}/{len(flying)} routes finished"
        if swarm.survey_mission:
            done, total = swarm.strips_done
            progress = f"{done}/{total} strips, {len(swarm.lost)} lost, {len(swarm.out_of_contact)} out of contact"
            if swarm.choosing:
                progress = "choosing strips"
            elif swarm.survey_done:
                progress += ", area DONE"
            elif swarm.finished:
                progress += ", area INCOMPLETE"
        mode_text = (f"{mission_name} mission {progress} "
                     "| M: exit mission | R: restart mission")
    else:
        mode_text = ("Manual mode - V-formation" if swarm.formation
                     else "Manual mode - Flocking")
        if any(drone.route for drone in drones):
            mode_text += " | M: resume mission"
    if area_edit_mode:
        mode_text = "Survey-area selection: drag left mouse to draw rectangle | A: exit"
    elif survey_area is not None:
        mode_text += " | A: draw area | P: preview strips | S: start survey"
    else:
        mode_text += " | A: define survey area"
    screen.blit(font.render(mode_text, True, (220, 220, 220)), (10, 10))
    box = survey_area
    if drag_start is not None and drag_current is not None:
        box = pygame.Rect(drag_start, (drag_current[0] - drag_start[0],
                                       drag_current[1] - drag_start[1]))
        box.normalize()
    if box is not None:
        count = drones_for_area(box, sum(d.alive for d in drones))
        info = f"area {area_m2(box):.0f} m2 -> {count} drones"
        screen.blit(font.render(info, True, (240, 210, 120)), (10, 54))
    status = (f"packet loss {int(swarm.loss * 100)}% | collisions {swarm.hits} "
              "")
    if swarm.survey_mission:
        status = f"covered {swarm.coverage:.0f}% | " + status
    if swarm.wind:
        status = f"wind {swarm.wind.velocity.length():.0f} m/s | " + status
        start, blow = pygame.math.Vector2(960, 70), swarm.wind.velocity * 5
        pygame.draw.line(screen, (170, 220, 255), start - blow / 2, start + blow / 2, 3)
        pygame.draw.circle(screen, (170, 220, 255), start + blow / 2, 5)
    if swarm.gps:
        status = "GPS noise on | " + status
        for d in drones:                  # where each drone thinks it is
            pygame.draw.circle(screen, (230, 170, 90), d.estimate, 3)
    screen.blit(font.render(status, True, (170, 170, 185)), (10, 32))
    keys = "Keys: F, W, G, L, M, R, C, A, P, S, SPACE, BKSP = reset, click drone in mission = kill"
    screen.blit(font.render(keys, True, (130, 130, 145)), (10, screen.get_height() - 24))
