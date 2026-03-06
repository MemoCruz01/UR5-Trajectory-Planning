#!/usr/bin/env python3
"""
Create a professional PDF report for the UR5 Trajectory Planning Project
"""

from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.lib.units import cm
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, PageBreak
from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT
import os

# Output file path
output_path = "UR5_Project_Report.pdf"
current_dir = os.path.dirname(os.path.abspath(__file__))
pdf_path = os.path.join(current_dir, output_path)

# Create PDF document
doc = SimpleDocTemplate(pdf_path, pagesize=A4, topMargin=1*cm, bottomMargin=1*cm)
story = []

# Define styles
styles = getSampleStyleSheet()
title_style = ParagraphStyle(
    'CustomTitle',
    parent=styles['Heading1'],
    fontSize=24,
    textColor=colors.HexColor('#1a1a1a'),
    spaceAfter=6,
    alignment=TA_CENTER,
    fontName='Helvetica-Bold'
)

heading_style = ParagraphStyle(
    'CustomHeading',
    parent=styles['Heading2'],
    fontSize=14,
    textColor=colors.HexColor('#2d8f2d'),
    spaceAfter=12,
    spaceBefore=12,
    fontName='Helvetica-Bold'
)

body_style = ParagraphStyle(
    'CustomBody',
    parent=styles['Normal'],
    fontSize=10,
    spaceAfter=6,
    alignment=TA_LEFT,
    fontName='Helvetica'
)

# ===== TITLE =====
story.append(Paragraph("UR5 Trajectory Planning Project", title_style))
story.append(Paragraph("Complete 3D Geometric Modeling & Trajectory Planning Solution", body_style))
story.append(Spacer(1, 0.5*cm))

# ===== SECTION 1: PROJECT OVERVIEW =====
story.append(Paragraph("1. PROJECT OVERVIEW", heading_style))
overview_text = (
    "This project implements forward and inverse kinematics for the UR5 collaborative robot, "
    "integrated with 3D trajectory planning and visualization. It demonstrates advanced robotics "
    "concepts including geometric modeling, trajectory generation, and workspace analysis for "
    "industrial applications."
)
story.append(Paragraph(overview_text, body_style))
story.append(Spacer(1, 0.4*cm))

# ===== SECTION 2: CORE FILES =====
story.append(Paragraph("2. CORE FILES & COMPONENTS", heading_style))
files_data = [
    ['File', 'Description'],
    ['DH_parameters.m', 'Denavit-Hartenberg parameters for UR5 robot configuration'],
    ['forward_kinematics.m', 'Computes end-effector pose from joint angles'],
    ['inverse_kinematics.m', 'Solves joint angles from desired end-effector position'],
    ['generate_trajectory.m', 'Creates smooth trajectories with waypoints'],
    ['Main_Trajectory.m', 'Main execution script - run this to see results'],
    ['visualize_robot_3d.m', 'Displays 3D robot configuration and workspace'],
    ['visualize_trajectory_static.m', 'Visualizes planned trajectories'],
]

files_table = Table(files_data, colWidths=[3.5*cm, 11*cm])
files_table.setStyle(TableStyle([
    ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#2d8f2d')),
    ('TEXTCOLOR', (0, 0), (-1, 0), colors.whitesmoke),
    ('ALIGN', (0, 0), (-1, -1), 'LEFT'),
    ('VALIGN', (0, 0), (-1, -1), 'TOP'),
    ('FONTNAME', (0, 0), (-1, 0), 'Helvetica-Bold'),
    ('FONTSIZE', (0, 0), (-1, 0), 10),
    ('BOTTOMPADDING', (0, 0), (-1, 0), 12),
    ('GRID', (0, 0), (-1, -1), 1, colors.grey),
    ('FONT', (0, 1), (-1, -1), 'Helvetica'),
    ('FONTSIZE', (0, 1), (-1, -1), 9),
    ('ROWBACKGROUNDS', (0, 1), (-1, -1), [colors.white, colors.HexColor('#f5f5f5')]),
]))
story.append(files_table)
story.append(Spacer(1, 0.4*cm))

# ===== SECTION 3: KEY ALGORITHMS =====
story.append(Paragraph("3. KEY ALGORITHMS IMPLEMENTED", heading_style))
algorithms_data = [
    ['Algorithm', 'Description'],
    ['Forward Kinematics (FK)', 'DH transformation matrices to compute pose'],
    ['Inverse Kinematics (IK)', 'Analytical & numerical solutions for joint configuration'],
    ['Trajectory Planning', 'Polynomial interpolation for smooth 6D paths'],
    ['Workspace Analysis', 'Computation of reachable and singularity regions'],
    ['3D Visualization', 'Real-time rendering of robot and trajectories'],
]

algo_table = Table(algorithms_data, colWidths=[4*cm, 11*cm])
algo_table.setStyle(TableStyle([
    ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#2d8f2d')),
    ('TEXTCOLOR', (0, 0), (-1, 0), colors.whitesmoke),
    ('ALIGN', (0, 0), (-1, -1), 'LEFT'),
    ('VALIGN', (0, 0), (-1, -1), 'TOP'),
    ('FONTNAME', (0, 0), (-1, 0), 'Helvetica-Bold'),
    ('FONTSIZE', (0, 0), (-1, 0), 10),
    ('BOTTOMPADDING', (0, 0), (-1, 0), 12),
    ('GRID', (0, 0), (-1, -1), 1, colors.grey),
    ('FONT', (0, 1), (-1, -1), 'Helvetica'),
    ('FONTSIZE', (0, 1), (-1, -1), 9),
    ('ROWBACKGROUNDS', (0, 1), (-1, -1), [colors.white, colors.HexColor('#f5f5f5')]),
]))
story.append(algo_table)
story.append(Spacer(1, 0.4*cm))

# ===== SECTION 4: HOW TO RUN =====
story.append(Paragraph("4. HOW TO RUN THE PROJECT", heading_style))
instructions = [
    "1. Open MATLAB and navigate to project folder",
    "2. Run: Main_Trajectory.m",
    "3. Script will display:",
    "&nbsp;&nbsp;&nbsp;&nbsp;• 3D robot configuration with DH parameters",
    "&nbsp;&nbsp;&nbsp;&nbsp;• Forward kinematics verification",
    "&nbsp;&nbsp;&nbsp;&nbsp;• Inverse kinematics solutions",
    "&nbsp;&nbsp;&nbsp;&nbsp;• Animated trajectory visualization",
    "&nbsp;&nbsp;&nbsp;&nbsp;• Workspace analysis plots",
]
for instruction in instructions:
    story.append(Paragraph(instruction, body_style))
story.append(Spacer(1, 0.4*cm))

# ===== SECTION 5: PROJECT FEATURES =====
story.append(Paragraph("5. PROJECT FEATURES", heading_style))
features_data = [
    ['Feature', 'Description'],
    ['Complete UR5 Kinematic Model', 'Based on manufacturer specifications'],
    ['Multiple IK Solutions', 'Analytical & numerical approaches'],
    ['Smooth Trajectory Generation', 'Polynomial interpolation with constraints'],
    ['3D Visualization', 'Interactive 3D plotting with animation'],
    ['Debug & Test Suite', 'Comprehensive test files for validation'],
    ['GitHub Repository', 'Professional version control & documentation'],
]

features_table = Table(features_data, colWidths=[4*cm, 11*cm])
features_table.setStyle(TableStyle([
    ('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#2d8f2d')),
    ('TEXTCOLOR', (0, 0), (-1, 0), colors.whitesmoke),
    ('ALIGN', (0, 0), (-1, -1), 'LEFT'),
    ('VALIGN', (0, 0), (-1, -1), 'TOP'),
    ('FONTNAME', (0, 0), (-1, 0), 'Helvetica-Bold'),
    ('FONTSIZE', (0, 0), (-1, 0), 10),
    ('BOTTOMPADDING', (0, 0), (-1, 0), 12),
    ('GRID', (0, 0), (-1, -1), 1, colors.grey),
    ('FONT', (0, 1), (-1, -1), 'Helvetica'),
    ('FONTSIZE', (0, 1), (-1, -1), 9),
    ('ROWBACKGROUNDS', (0, 1), (-1, -1), [colors.white, colors.HexColor('#f5f5f5')]),
]))
story.append(features_table)
story.append(Spacer(1, 0.6*cm))

# ===== SECTION 6: GITHUB =====
story.append(Paragraph("6. GITHUB REPOSITORY", heading_style))
github_url = "https://github.com/MemoCruz01/UR5-Trajectory-Planning"
story.append(Paragraph(f"<b>Repository:</b> {github_url}", body_style))

# Build PDF
doc.build(story)
print(f"\n✓ PDF created successfully: {pdf_path}\n")
