#!/usr/bin/env python3

# This file is copied from the am2b code of the Chair of Applied Mechanics (TUM) and was created by Philipp Seiwald. Before reusing or distributing, ask the Chair of Applied Mechanics (TUM).

# This file is part of am2b.
# Copyright (C) 2021 Chair of Applied Mechanics, Technical University of Munich
# https://www.mec.ed.tum.de/am


## \package viewer.viewertools.convert3DFile
# **Stand-alone** Python script to convert 3D file formats.
#
#  * Supported **input** file-formats: `.wrl`, `.ply`, `.stl`, and `.toml` (SSV)
#  * Supported **output** file-formats: `.blend`, `.ply`, and `.stl`
#
# The main functionality is performed by the \ref Process() function.
#
# \remark To get a list of all available command-line options call
# \code
# ./viewertools/convert3DFile.py -h
# \endcode
#
# \attention This script uses `libviewer.py`. In order to find `libviewer.py` this script has to lie in a folder called `viewertools` and has to be called from the
# superior folder (`./viewertools/convert3DFile.py`).


# Load viewer library
# -------------------
import sys
sys.path.append('viewertools')
from libviewer import * # NOQA


## Container for command line arguments passed to this script
class cls_CommandLineArguments(object):
    ## Constructor
    def __init__(self):
        ## Path to blender executable to use
        self.BlenderExecutablePath = Core_Blender_GetDefaultBlenderExecutablePath()
        ## Path to input `.wrl`, `.ply`, `.stl`, or `.toml` (SSV) file (absolute or relative to current working directory)
        self.InputFilePath = ""
        ## List of paths to output `.blend`, `.ply`, or `.stl` files (absolute or relative to current working directory)
        self.OutputFilePaths = []
        ## Custom name of object (and corresponding mesh) within [Blender](https://www.blender.org/) (only for `.blend` output)
        self.BLENDObjectName = "UNKNOWN"
        ## Format of `.ply` file(s) (choose either `ascii`, `binary_little_endian`, or `binary_big_endian`) (only for `.ply` output)
        self.PLYFormat = 'binary_little_endian'
        ## If `True` the `.stl` file(s) is/are written in binary format, otherwise in ascii format (only for `.stl` output)
        self.STLBinary = False
        ## Scaling to be applied to the mesh (use `None` for no scaling)
        self.Scaling = None
        ## Rotation to be applied to the mesh (use `None` for no rotation)
        self.Rotation = None
        ## Translation to be applied to the mesh (use `None` for no translation)
        self.Translation = None
        ## If `True` all linked materials are converted to corresponding vertex colors in the mesh
        self.ConvertVertexColors = False
        ## If `True` the confidence is encoded as corresponding vertex colors in the mesh
        self.EncodeConfidenceAsColor = False
        ## If `True` the normal buffer of the mesh is cleared
        self.ClearNormalBuffer = False
        ## If `True` the color buffer of the mesh is cleared
        self.ClearColorBuffer = False
        ## If `True` the confidence buffer of the mesh is cleared
        self.ClearConfidenceBuffer = False
        ## If `True` the material buffer of the mesh is cleared
        self.ClearMaterialBuffer = False
        # Count of discretizing steps for approximating the angle \f$ \pi \f$ (has to be greater than 1) (only for SSV input)
        self.SSVStepsPerPi = 32
        ## Flag to enable/disable writing enhanced console output
        self.Verbose = False
        ## If `True` no console output is written at all
        self.Silence = False

    ## Parses the command line arguments passed to this script
    def Parse(self):
        # Reset list of output files
        self.OutputFilePaths = []

        # Iterate through all command line arguments passed to this script
        for i, CurrentArgument in enumerate(sys.argv):
            NextArgument = None
            if i + 1 < len(sys.argv):
                NextArgument = sys.argv[i + 1].replace("\"", '').replace("'", '')

            # Skip first argument (this is always the program name)
            if i == 0:
                pass
            elif CurrentArgument == '--blender':
                self.BlenderExecutablePath = NextArgument
            elif CurrentArgument == '-i' or CurrentArgument == '--infile':
                self.InputFilePath = NextArgument
            elif CurrentArgument == '-o' or CurrentArgument == '--outfile':
                self.OutputFilePaths.append(NextArgument)
            elif CurrentArgument == '--blend-name':
                self.BLENDObjectName = NextArgument
            elif CurrentArgument == '--ply-format':
                self.PLYFormat = NextArgument
            elif CurrentArgument == '--stl-binary':
                self.STLBinary = True
            elif CurrentArgument == '--scale':
                self.Scaling = IO_File_ParseFloatList(NextArgument)
            elif CurrentArgument == '--rotate':
                self.Rotation = IO_File_ParseFloatList(NextArgument)
            elif CurrentArgument == '--translate':
                self.Translation = IO_File_ParseFloatList(NextArgument)
            elif CurrentArgument == '--convert-vertex-colors':
                self.ConvertVertexColors = True
            elif CurrentArgument == '--encode-confidence':
                self.EncodeConfidenceAsColor = True
            elif CurrentArgument == '--clear-normal-buffer':
                self.ClearNormalBuffer = True
            elif CurrentArgument == '--clear-color-buffer':
                self.ClearColorBuffer = True
            elif CurrentArgument == '--clear-confidence-buffer':
                self.ClearConfidenceBuffer = True
            elif CurrentArgument == '--clear-material-buffer':
                self.ClearMaterialBuffer = True
            elif CurrentArgument == '-p' or CurrentArgument == '--steps-per-pi':
                self.SSVStepsPerPi = max(int(NextArgument), 2)
            elif CurrentArgument == '-v' or CurrentArgument == '--verbose':
                self.Verbose = True
            elif CurrentArgument == '-s' or CurrentArgument == '--silence':
                self.Silence = True
            # Command line help
            elif CurrentArgument == '-h' or CurrentArgument == '--help':
                sys.stdout.write('\n')
                sys.stdout.write('Converts a given 3D file into other file formats\n')
                sys.stdout.write('This program is part of am2b.\n')
                sys.stdout.write('Copyright (C) 2021 Chair of Applied Mechanics, Technical University of Munich\n')
                sys.stdout.write('https://www.mw.tum.de/am/\n')
                sys.stdout.write('\n')
                sys.stdout.write('Syntax: ' + __file__ + ' [OPTION]...\n\n')
                sys.stdout.write('Options:\n')
                sys.stdout.write('  -h, --help                 prints information on how to use this script to the console\n')
                sys.stdout.write('  --blender PATH             select path to blender executable (uses system default if not specified)\n')
                sys.stdout.write('  -i, --infile INFILE        select path to input file (.wrl, .ply or .stl)\n')
                sys.stdout.write('  -o, --outfile OUTFILE      select path to output file (.blend, .ply, or .stl) (use this option multiple times for multiple output files)\n')
                sys.stdout.write('  --blend-name NAME          select name of corresponding Blender object and mesh\n')
                sys.stdout.write('  --ply-format FORMAT        select the format of the .ply file (either `ascii`, `binary_little_endian` (default), or `binary_big_endian`))\n')
                sys.stdout.write('  --stl-binary               choose to write the .stl file in binary format (ascii is default)\n')
                sys.stdout.write('  --scale x,y,z              specifies the scaling to be applied to the mesh (default: "1.0,1.0,1.0")\n')
                sys.stdout.write('  --rotate w,x,y,z           specifies the rotation (as quaternion) to be applied to the mesh (default: "1.0,0.0,0.0,0.0")\n')
                sys.stdout.write('  --translate x,y,z          specifies the translation to be applied to the mesh (default: "0.0,0.0,0.0")\n')
                sys.stdout.write('  --convert-vertex-colors    choose to convert all linked materials to corresponding vertex colors of the mesh\n')
                sys.stdout.write('  --encode-confidence        choose to encode the confidence as corresponding vertex colors of the mesh\n')
                sys.stdout.write('  --clear-normal-buffer      choose to clear the (per-vertex) normal buffer of the mesh\n')
                sys.stdout.write('  --clear-color-buffer       choose to clear the (per-vertex) color buffer of the mesh\n')
                sys.stdout.write('  --clear-confidence-buffer  choose to clear the (per-vertex) confidence buffer of the mesh\n')
                sys.stdout.write('  --clear-material-buffer    choose to clear the (per-triangle) material buffer of the mesh\n')
                sys.stdout.write('  -p, --steps-per-pi         count of discretizing steps for approximating the angle pi (only for SSV input) (has to be greater than 1)\n')
                sys.stdout.write('  -v, --verbose              enable enhanced console output\n')
                sys.stdout.write('  -s, --silence              disable any console output (except for errors and warnings)\n')
                sys.stdout.write('\n')
                sys.stdout.write('SSV Generation through TOML Input\n')
                sys.stdout.write('---------------------------------\n')
                sys.stdout.write('This script supports generation of SSV segments through a specification in the TOML format. For this, the input TOML file must have\n')
                sys.stdout.write('the following structure:\n')
                sys.stdout.write('\n')
                sys.stdout.write('[Example-Point-Element]\n')
                sys.stdout.write('Points = [[0.0, 0.0, 0.0]]\n')
                sys.stdout.write('Radius = 0.3\n')
                sys.stdout.write('\n')
                sys.stdout.write('[Example-Line-Element]\n')
                sys.stdout.write('Points = [[0.0, 0.0, 1.0], [1.0, 0.0, 1.0]]\n')
                sys.stdout.write('Radius = 0.2\n')
                sys.stdout.write('\n')
                sys.stdout.write('[Example-Triangle-Element]\n')
                sys.stdout.write('Points = [[0.0, 0.0, 2.0], [1.0, 0.0, 2.0], [0.0, 1.0, 2.0]]\n')
                sys.stdout.write('Radius = 0.1\n')
                sys.stdout.write('\n')
                sys.stdout.write('Note that the table names do not matter neither does their hierarchy. Instead elements are identified by the keys \'Points\' and \'Radius\'.\n')

                # Exit program after displaying help
                quit()

        # Check user input
        if self.InputFilePath == "":
            sys.stdout.write('ERROR: Please specify the input file with -i or --infile!\n')
            quit()
        if not (self.InputFilePath.lower().endswith('.wrl') or self.InputFilePath.lower().endswith('.ply') or self.InputFilePath.lower().endswith('.stl') or self.InputFilePath.lower().endswith('.toml')):
            sys.stdout.write('ERROR: The input file has to be a .wrl, .ply, .stl, or .toml file!\n')
            quit()
        if len(self.OutputFilePaths) == 0:
            sys.stdout.write('ERROR: Please specify at least one output file with -o or --outfile!\n')
            quit()
        for OutputFilePath in self.OutputFilePaths:
            if not (OutputFilePath.lower().endswith('.blend') or OutputFilePath.lower().endswith('.ply') or OutputFilePath.lower().endswith('.stl')):
                sys.stdout.write('ERROR: The output files have to be .blend, .ply, or .stl files!\n')
                quit()
        if self.PLYFormat not in ["ascii", "binary_little_endian", "binary_big_endian"]:
            sys.stdout.write('ERROR: Format of .ply file has to be either `ascii`, `binary_little_endian`, or `binary_big_endian`!\n')
            quit()
        if self.Scaling is not None and len(self.Scaling) != 3:
            sys.stdout.write('ERROR: The scaling has to be a list of 3 floating point numbers (e.g. "1.0,1.0,1.0" for x,y,z)!\n')
            quit()
        if self.Rotation is not None and len(self.Rotation) != 4:
            sys.stdout.write('ERROR: The rotation has to be a list of 4 floating point numbers (e.g. "1.0,0.0,0.0,0.0" for w,x,y,z)!\n')
            quit()
        if self.Translation is not None and len(self.Translation) != 3:
            sys.stdout.write('ERROR: The translation has to be a list of 3 floating point numbers (e.g. "0.0,0.0,0.0" for x,y,z)!\n')
            quit()


## Main processing function
#
# Following steps are perfomed:
# * read input file and convert it to an internal mesh format
# * perform different operations on the mesh (optional)
# * write output file(s) from internal mesh format
def Process():
    # Get arguments from command line
    # -------------------------------
    CommandLineArguments = cls_CommandLineArguments()
    CommandLineArguments.Parse()

    # Force running within Blender (optional)
    # ---------------------------------------
    BlenderNecessary = False # Is it necessary for this script to run within Blender?
    for OutputFilePath in CommandLineArguments.OutputFilePaths:
        if OutputFilePath.lower().endswith('.blend'):
            BlenderNecessary = True
    if BlenderNecessary == True:
        Core_Blender_RunWithinBlender(CommandLineArguments.BlenderExecutablePath, os.path.realpath(__file__), True)

    # Data import
    # -----------
    if CommandLineArguments.Silence == False:
        LOG_INFO("Started reading input file '" + CommandLineArguments.InputFilePath + "'... (" + datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S") + ")\n")
    StartTime = time.time()
    InputMesh = None
    if CommandLineArguments.InputFilePath.lower().endswith('.wrl'):
        InputFileParser = cls_IO_VRMLParser()
        if InputFileParser.ReadVRMLFile(CommandLineArguments.InputFilePath, CommandLineArguments.Verbose) == False:
            LOG_ERROR("Could not read input file!\n")
            exit()
        InputMesh = InputFileParser.ConvertToCGMesh(CommandLineArguments.Verbose)
    elif CommandLineArguments.InputFilePath.lower().endswith('.ply'):
        InputFileParser = cls_IO_PLYParser()
        if InputFileParser.ReadPLYFile(CommandLineArguments.InputFilePath, CommandLineArguments.Verbose) == False:
            LOG_ERROR("Could not read input file!\n")
            exit()
        InputMesh = InputFileParser.ConvertToCGMesh(CommandLineArguments.Verbose)
    elif CommandLineArguments.InputFilePath.lower().endswith('.stl'):
        InputFileParser = cls_IO_STLParser()
        if InputFileParser.ReadSTLFile(CommandLineArguments.InputFilePath, CommandLineArguments.Verbose) == False:
            LOG_ERROR("Could not read input file!\n")
            exit()
        InputMesh = InputFileParser.ConvertToCGMesh(CommandLineArguments.Verbose)
    elif CommandLineArguments.InputFilePath.lower().endswith('.toml'):
        SSVSegment = Core_TOML_ParseSimpleTOMLSSVSegmentFromFile(CommandLineArguments.InputFilePath)
        if SSVSegment is None:
            quit()
        InputMesh = SSVSegment.CreateMesh(CommandLineArguments.SSVStepsPerPi)
    if InputMesh is None:
        LOG_ERROR("Could not convert input file!\n")
        exit()
    EndTime = time.time()
    if CommandLineArguments.Silence == False:
        LOG_INFO("Finished reading input file '" + CommandLineArguments.InputFilePath + "'! (" + datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S") + " - duration: " + str("%.3f" % (EndTime - StartTime)) + " seconds)\n")

    # Processing
    # ----------
    if CommandLineArguments.Silence == False:
        LOG_INFO("Started processing mesh'... (" + datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S") + ")\n")
    StartTime = time.time()

    # Remove unused data
    RemovedUnusedData = cls_Geometry_CGMeshTools.Cleanup(InputMesh)
    if CommandLineArguments.Silence == False:
        LOG_INFO("Removed unused data (vertices=" + str(RemovedUnusedData[0]) + ", materials=" + str(RemovedUnusedData[1]) + ")\n")

    # Scale mesh
    if CommandLineArguments.Scaling is not None:
        InputMesh.Scale(numpy.array(CommandLineArguments.Scaling, dtype=float))
        if CommandLineArguments.Silence == False:
            LOG_INFO("Applied scaling\n")

    # Rotate mesh
    if CommandLineArguments.Rotation is not None:
        InputMesh.RotateFromQuaternion(CommandLineArguments.Rotation)
        if CommandLineArguments.Silence == False:
            LOG_INFO("Applied rotation\n")

    # Translate mesh
    if CommandLineArguments.Translation is not None:
        InputMesh.Translate(numpy.array(CommandLineArguments.Translation, dtype=float))
        if CommandLineArguments.Silence == False:
            LOG_INFO("Applied translation\n")

    # Re-normalize
    InputMesh.NormalizeNormals()
    if CommandLineArguments.Silence == False:
        LOG_INFO("Re-normalized all normals\n")

    # Convert materials to vertex colors
    if CommandLineArguments.ConvertVertexColors == True:
        cls_Geometry_CGMeshTools.ConvertMaterialsToVertexColor(InputMesh, assignedVertexColorMaterialName="VertexColorMaterial")
        if CommandLineArguments.Silence == False:
            LOG_INFO("Converted materials to vertex color\n")

    # Convert confidence buffer to vertex colors
    if CommandLineArguments.EncodeConfidenceAsColor == True:
        InputMesh.ConvertConfidenceToColor()
        if CommandLineArguments.Silence == False:
            LOG_INFO("Encoded confidence as vertex color\n")

    # Clear normal buffer
    if CommandLineArguments.ClearNormalBuffer == True:
        InputMesh.NormalBuffer = []
        if CommandLineArguments.Silence == False:
            LOG_INFO("Cleared normal buffer\n")

    # Clear color buffer
    if CommandLineArguments.ClearColorBuffer == True:
        InputMesh.ColorBuffer = []
        if CommandLineArguments.Silence == False:
            LOG_INFO("Cleared color buffer\n")

    # Clear confidence buffer
    if CommandLineArguments.ClearConfidenceBuffer == True:
        InputMesh.ConfidenceBuffer = []
        if CommandLineArguments.Silence == False:
            LOG_INFO("Cleared confidence buffer\n")

    # Clear material buffer
    if CommandLineArguments.ClearMaterialBuffer == True:
        InputMesh.MaterialBuffer = []
        InputMesh.SetMaterialIndices(None)
        if CommandLineArguments.Silence == False:
            LOG_INFO("Cleared material buffer\n")

    # Finish processing
    EndTime = time.time()
    if CommandLineArguments.Silence == False:
        LOG_INFO("Finished processing mesh! (" + datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S") + " - duration: " + str("%.3f" % (EndTime - StartTime)) + " seconds)\n")

    # Data export
    # -----------
    for OutputFilePath in CommandLineArguments.OutputFilePaths:
        if CommandLineArguments.Silence == False:
            LOG_INFO("Started writing output file '" + OutputFilePath + "'... (" + datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S") + ")\n")
        StartTime = time.time()
        if OutputFilePath.lower().endswith('.blend'):
            # Switch to object mode
            if bpy.ops.object.mode_set.poll():
                bpy.ops.object.mode_set(mode='OBJECT')

            # Select all lamps and delete them
            bpy.ops.object.select_all(action='DESELECT')
            bpy.ops.object.select_by_type(type='LIGHT')
            bpy.ops.object.delete(use_global=False)

            # Select all meshs and delete them
            bpy.ops.object.select_all(action='DESELECT')
            bpy.ops.object.select_by_type(type='MESH')
            bpy.ops.object.delete(use_global=False)

            # Delete meshes (geometry) connected to objects
            for item in bpy.data.meshes:
                bpy.data.meshes.remove(item)

            # Deselect everything
            bpy.ops.object.select_all(action='DESELECT')

            # Create Blender mesh and object and link to scene
            BlenderObject, BlenderMesh = InputMesh.CreateBlenderObject(CommandLineArguments.BLENDObjectName, CommandLineArguments.BLENDObjectName, True, True, False)
            if BlenderObject is None or BlenderMesh is None:
                LOG_ERROR("Could not create Blender object or mesh!\n")
                exit()
            Core_Blender_LinkToScene(BlenderObject)

            # Save `.blend` file
            if BLENDER_VERSION_PRE_2_83:
                bpy.ops.wm.save_as_mainfile(filepath=OutputFilePath)
            else:
                bpy.ops.wm.save_mainfile(filepath=OutputFilePath)
        elif OutputFilePath.lower().endswith('.ply'):
            OutputFileParser = cls_IO_PLYParser()
            OutputFileParser.ConvertFromCGMesh(InputMesh, True)
            OutputFileParser.WritePLYFile(OutputFilePath, CommandLineArguments.PLYFormat)
        elif OutputFilePath.lower().endswith('.stl'):
            OutputFileParser = cls_IO_STLParser()
            OutputFileParser.ConvertFromCGMesh(InputMesh, True)
            OutputFileParser.WriteSTLFile(OutputFilePath, CommandLineArguments.STLBinary)
        EndTime = time.time()
        if CommandLineArguments.Silence == False:
            LOG_INFO("Finished writing output file '" + OutputFilePath + "'! (" + datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S") + " - duration: " + str("%.3f" % (EndTime - StartTime)) + " seconds)\n")


# Trigger main processing function
if __name__ == "__main__":
    Process()
