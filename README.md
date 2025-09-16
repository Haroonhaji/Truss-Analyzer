# Truss-Analyzer
A Python-based structural analysis tool for 2D truss systems using the finite element method.
This program performs linear static analysis of planar truss structures by calculating nodal displacements, support reactions, and internal member forces. Users can input node coordinates, member connectivity, material properties, applied loads, and boundary conditions interactively.

Features :

  1) Accepts arbitrary 2D truss geometries defined by user input
  
  2) Supports arbitrary loading and boundary conditions
  
  3) Outputs nodal displacements (in meters), support reactions (in kN), and member axial forces (in kN)
  
  4) Uses consistent SI units: lengths in meters, forces in kiloNewtons (kN), stresses in Pascals (Pa)
  
  5) Handles singular matrix errors (e.g., insufficient supports) gracefully with user feedback

Usage :

  1) Run the script and follow prompts to input:
  
  2) Number of nodes and their (x, y) coordinates in meters (m)
  
  3) Number of members and their connecting node indices
  
  4) Material Elastic Modulus E in Pascals (Pa)
  
  5) Cross-sectional Area A in square meters (m²)
  
  6) Number of applied loads and their values at nodes in kiloNewtons (kN)
  
  7) Number of supports and their fixed displacement conditions (x and y)

Outputs include:

  1) Nodal displacements in meters (m)
  
  2) Reaction forces at supports in kiloNewtons (kN)
  
  3) Axial forces in members in kiloNewtons (kN)
