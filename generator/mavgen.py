#!/usr/bin/env python

'''parse a MAVLink protocol XML file and generate a python implementation

Copyright Andrew Tridgell 2011
Released under GNU GPL version 3 or later

General process:
 - each filename passed in:
    - may be validated, based on --validate
    - is parsed using mavparse.MAVXML into an xml document and appended to a list, "xml and xml2"

 - expand_includes is called to do a breadth-first search of the xml
    documents structure inferred by the <include> tags in each
    document, expanding the xml list from its base (just the ones on
    the commandline) to the entire structure

 - update_includes works on the xml list created by expand_includes
    - any xml document with no includes is added to the "done" list (there must be at least one of these)
    - it repeatedly calls update_one_iteration
    - each iteration is intended to include the crcs and other information from includes into the xml document doing the include

'''

from __future__ import print_function
from future import standard_library
standard_library.install_aliases()
from builtins import object
import os
import re
import sys
from . import mavparse

# XSD schema file
schemaFile = os.path.join(os.path.dirname(os.path.realpath(__file__)), "mavschema.xsd")

# Set defaults for generating MAVLink code
DEFAULT_WIRE_PROTOCOL = mavparse.PROTOCOL_1_0
DEFAULT_LANGUAGE = 'Python'
DEFAULT_ERROR_LIMIT = 200
DEFAULT_VALIDATE = True
DEFAULT_STRICT_UNITS = False

MAXIMUM_INCLUDE_FILE_NESTING = 5

# List the supported languages. This is done globally because it's used by the GUI wrapper too
# Right now, 'JavaScript' ~= 'JavaScript_Stable', in the future it may be made equivalent to 'JavaScript_NextGen'
supportedLanguages = ["C", "CS", "JavaScript", "JavaScript_Stable","JavaScript_NextGen", "TypeScript", "Python", "Lua", "WLua", "ObjC", "Swift", "Java", "C++11","xmldiff"]

# per-run multi-file dict/s describing key attributes of the xml as strings to key on. 
globaldict1 = {}
globaldict2 = {}

def mavgen(opts, args, args2=""):
    """Generate mavlink message formatters and parsers (C and Python ) using options
    and args where args are a list of xml files. This function allows python
    scripts under Windows to control mavgen using the same interface as
    shell scripts under Unix"""

    xml = []
    xml2 = []
    all_files = set()
    all_files2 = set()

    #print("zzzzzz")

    # Enable validation by default, disabling it if explicitly requested
    if opts.validate:
        try:
            from lxml import etree
            with open(schemaFile, 'r') as f:
                xmlschema_root = etree.parse(f)
                if not opts.strict_units:
                    # replace the strict "SI_Unit" list of known unit strings with a more generic "xs:string" type
                    for elem in xmlschema_root.iterfind('xs:attribute[@name="units"]', xmlschema_root.getroot().nsmap):
                        elem.set("type", "xs:string")
                xmlschema = etree.XMLSchema(xmlschema_root)
        except ImportError:
            print("WARNING: Failed to import lxml module etree. Are lxml, libxml2 and libxslt installed? XML validation will not be performed", file=sys.stderr)
            opts.validate = False
        except etree.XMLSyntaxError as err:
            print("WARNING: XML Syntax Errors detected in %s XML schema file. XML validation will not be performed" % schemaFile, file=sys.stderr)
            print(str(err.error_log), file=sys.stderr)
            opts.validate = False
        except Exception as e:
            print("Exception:", e)
            print("WARNING: Unable to load XML validator libraries. XML validation will not be performed", file=sys.stderr)
            opts.validate = False

    def expand_includes(type=1):
        """Expand includes. Root files already parsed objects in the xml list."""

        def expand_oneiteration(type=1):
            '''takes the list of xml files to process and finds includes which
            have not already been turned into xml documents added to
            xml files to process, turns them into xml documents and
            adds them to the xml files list.  Returns false if no more
            documents were added.
            '''
            includeadded = False

            # for x in xml2[:]:
            #     for i in x.include:
            #         fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
            #         all_files2.add(fname)

            if type == 1:
                for x in xml[:]:
                    for i in x.include:
                        fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
                        #print("1",fname)
                        # Only parse new include files
                        if fname in all_files:
                            continue
                        # Validate XML file with XSD file if possible.
                        if opts.validate:
                            #print("1Validating %s" % fname)
                            if not mavgen_validate(fname):
                                print("ERROR Validation of %s failed" % fname)
                                exit(1)
 
                            pZ2 = None
                            for p2 in all_files2:
                                shortfname2 = os.path.basename(p2)
                                #print("5:",shortfname2,"x.f:",os.path.basename(fname))
                                if os.path.basename(fname) == shortfname2:
                                    pZ2 = p2
                                    break

                            if pZ2 != None:
                                mavgen_crosscheck(fname,pZ2)
                            else:
                                #print("3: not in other folder",fname)
                                pass

                        else:
                            print("Validation skipped for %s." % fname)
                        # Parsing
                        #print("1Parsing %s" % fname)
                        xml.append(mavparse.MAVXML(fname, opts.wire_protocol))
                        all_files.add(fname)
                        includeadded = True
                        
            else:
                for x in xml2[:]:
                    for i in x.include:
                        fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
                        #print("2",fname)
                        # Only parse new include files
                        if fname in all_files2:
                            continue
                        # Validate XML file with XSD file if possible.
                        if opts.validate:
                            #print("2Validating %s" % fname)
                            if not mavgen_validate(fname):
                                print("ERROR Validation of %s failed" % fname)
                                exit(1)

                            #shortfname2 = os.path.basename(fname)
 
                            pZ1 = None
                            for p1 in all_files:
                                shortfname = os.path.basename(p1)
                                #print("6:",shortfname,"x.f:",os.path.basename(fname))
                                if os.path.basename(fname) == shortfname:
                                    pZ1 = p1
                                    break                                

                            if pZ1 != None:
                                mavgen_crosscheck(fname,pZ1)
                            else:
                                print("4: not in other folder",fname)
                        else:
                            print("Validation skipped for %s." % fname)
                        # Parsing
                        #print("2Parsing %s" % fname)
                        xml2.append(mavparse.MAVXML(fname, opts.wire_protocol))
                        all_files2.add(fname)
                        includeadded = True
            return includeadded

        for i in range(MAXIMUM_INCLUDE_FILE_NESTING):
            if not expand_oneiteration(type):
                break

        if type == 1 and mavparse.check_duplicates(xml):
            print("1duplicates check failed")

        if type == 2 and mavparse.check_duplicates(xml2):
            print("2duplicates check failed")

    def update_includes():
        """Update dialects with crcs etc of included files.  Included files
        were already found and parsed into xml list in
        expand_includes().
        """

        # 1: Mark files that don't have includes as "done"
        done = []
        done2 = []
        for x in xml:
            #print("1:",x)
            if len(x.include) == 0:
                done.append(x)
                #print("\nFile with no includes found (ENDPOINT): %s" % x.filename )

        for x in xml2:
            #print("2:",x)
            if len(x.include) == 0:
                done2.append(x)
                #print("\nFile with no includes found (ENDPOINT): %s" % x.filename )



        if len(done) == 0 and len(done2) == 0:
            print("\nERROR in includes tree, no base found!")
            exit(1)

        #print("\n",done)

        # 2: Update all 'not done' files for which all includes have
        # been done.  Returns True if any updates were made
        def update_oneiteration():
            initial_done_length = len(done)
            for x in xml:
                #print("\nCHECK %s" % x.filename)
                if x in done:
                    #print("  already done, skip")
                    continue
                #check if all its includes were already done
                all_includes_done = True
                for i in x.include:
                    fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
                    if fname not in [d.filename for d in done]:
                        all_includes_done = False
                        break
                if not all_includes_done:
                    #print("  not all includes ready, skip")
                    continue
                #Found file where all includes are done
                done.append(x)
                #print("  all includes ready, add" )
                #now update it with the facts from all it's includes
                for i in x.include:
                    fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
                    #print("  include file %s" % i )
                    #Find the corresponding x
                    for ix in xml:
                        if ix.filename != fname:
                            continue
                        #print("    add %s" % ix.filename )
                        x.message_crcs.update(ix.message_crcs)
                        x.message_lengths.update(ix.message_lengths)
                        x.message_min_lengths.update(ix.message_min_lengths)
                        x.message_flags.update(ix.message_flags)
                        x.message_target_system_ofs.update(ix.message_target_system_ofs)
                        x.message_target_component_ofs.update(ix.message_target_component_ofs)
                        x.message_names.update(ix.message_names)
                        x.largest_payload = max(x.largest_payload, ix.largest_payload)
                        break

            for x in xml2:
                #print("\nCHECK %s" % x.filename)
                if x in done2:
                    #print("  already done, skip")
                    continue
                #check if all its includes were already done
                all_includes_done = True
                for i in x.include:
                    fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
                    if fname not in [d.filename for d in done2]:
                        all_includes_done = False
                        break
                if not all_includes_done:
                    #print("  not all includes ready, skip")
                    continue
                #Found file where all includes are done
                done2.append(x)
                #print("  all includes ready, add" )
                #now update it with the facts from all it's includes
                for i in x.include:
                    fname = os.path.abspath(os.path.join(os.path.dirname(x.filename), i))
                    #print("  include file %s" % i )
                    #Find the corresponding x
                    for ix in xml2:
                        if ix.filename != fname:
                            continue
                        #print("    add %s" % ix.filename )
                        x.message_crcs.update(ix.message_crcs)
                        x.message_lengths.update(ix.message_lengths)
                        x.message_min_lengths.update(ix.message_min_lengths)
                        x.message_flags.update(ix.message_flags)
                        x.message_target_system_ofs.update(ix.message_target_system_ofs)
                        x.message_target_component_ofs.update(ix.message_target_component_ofs)
                        x.message_names.update(ix.message_names)
                        x.largest_payload = max(x.largest_payload, ix.largest_payload)
                        break

            if len(done) == len(xml) and len(done2) == len(xml2):
                return False  # finished
            if len(done) == initial_done_length:
                # we've made no progress
                print("ERROR include tree can't be resolved, no base found!")
                exit(1)
            return True

        for i in range(MAXIMUM_INCLUDE_FILE_NESTING):
            #print("\nITERATION "+str(i))
            if not update_oneiteration():
                break

    def mavgen_make_dict(xmlfile, verbose=True):
            xmlfile = re.sub(   r"^.*message_definitions", "message_definitions" ,   xmlfile )

            dict1 = {}

            with open(xmlfile, 'r') as f :
                xmldocument = etree.parse(f)
                xmlschema.assertValid(xmldocument)


                    # enum info itseslf
                enumnodes = xmldocument.xpath('/mavlink/enums/enum')
                for node in enumnodes:
                    #print( "/mavlink/enums/enumname=",node.xpath("@name") )
                    path = "/mavlink/enums/enumname=%s" % (node.attrib['name'] )
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

                #enum's have entries
                entrynodes = xmldocument.xpath('/mavlink/enums/enum/entry')
                for node in entrynodes:
                    parentnode = node.getparent() #enum
                    path =  "/mavlink/enums/enumname=%s/entryname=%s/value=%s" % ( parentnode.attrib['name'],node.attrib['name'],node.attrib['value'])
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

                #enum description
                descriptionnodes = xmldocument.xpath('/mavlink/enums/enum/description')
                for node in descriptionnodes:
                    parentnode = node.getparent() #enum
                    #print(etree.tostring(node))
                    path = "/mavlink/enums/enumname=%s/enumdescription=%s" % (parentnode.attrib['name'],node.text )
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

                #enum's have entries which have params
                paramnodes = xmldocument.xpath('/mavlink/enums/enum/entry/param')
                for node in paramnodes:
                    parentnode = node.getparent() #entry
                    parentnode2 = parentnode.getparent() #enum
                    path = "/mavlink/enums/enumname=%s/entryname=%s/paramindex=%s" % ( parentnode2.attrib['name'],parentnode.attrib['name'],node.attrib['index'])
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

                #for element in xmldocument.iter( 'message',  'dscription', 'field'):        #messages

                # mesg info itseslf
                mesgnodes = xmldocument.xpath('/mavlink/messages/message')
                for node in mesgnodes:
                    #print( "/mavlink/messages/message/[id,weigth,height]",node)#xpath("@id|@height|@weight") )
                    path =  "/mavlink/messages/messagename=%s/id=%s" % ( node.attrib['name'],node.attrib['id'])
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

                #msg description
                msgdescriptionnodes = xmldocument.xpath('/mavlink/messages/message/description')
                for node in msgdescriptionnodes:
                    parentnode = node.getparent() #msg
                    #print(etree.tostring(node))
                    path = "/mavlink/messages/messagename=%s/msgdescription=%s" % (parentnode.attrib['name'],node.text )
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

                #fields in messages
                fieldsnodes = xmldocument.xpath('/mavlink/messages/message/field')
                for node in fieldsnodes:
                    #print( "/mavlink/messages/message/field/[type,name,units]",node.xpath("@type|@name|@units") )
                    parentnode = node.getparent() #message
                    units = ""
                    if node.attrib.has_key('units'):
                        units = node.attrib['units']
                    ftype = ""
                    if node.attrib.has_key('type'):
                        ftype = node.attrib['type']
                    fname = ""
                    if node.attrib.has_key('name'):
                        fname = node.attrib['name']
                    path = "/mavlink/messages/messagename=%s/fieldname=%s/fieldtype=%s/fieldunits=%s" % ( parentnode.attrib['name'],fname,ftype,units)
                    if verbose:
                        print( path )
                    dict1[path] = [node.sourceline,xmlfile]

            return dict1




    def mavgen_crosscheck(xmlfile, xmlfile2):

            xmlfile = re.sub(   r"^.*message_definitions", "message_definitions" ,   xmlfile )
            xmlfile2 = re.sub(   r"^.*message_definitions", "message_definitions" ,   xmlfile2 )

            print("cross checking ",xmlfile," with ",xmlfile2)
           
            # per-file dict/s describing key attributes of the xml as strings to key on.
            filedict1 = mavgen_make_dict(xmlfile,False)
            filedict2 = mavgen_make_dict(xmlfile2,False)

            #print("--NOT---------------------------------------------------------------------")
            for line1 in filedict1:
                globaldict1[line1] = filedict1[line1]
                #if not line1 in filedict2.keys():
                #    print("IN 2 NOT IN 1:FILE:%s LINE:%s %s" % (os.path.basename(filedict1[line1][1]),filedict1[line1][0],line1))  
            #print("--NOT---------------------------------------------------------------------") 
            for line2 in filedict2:
                globaldict2[line2] = filedict2[line2]
                #if not line2 in filedict1.keys():
                #    print("IN 1 NOT IN 2:FILE:%s LINE:%s %s" % (os.path.basename(filedict2[line2][1]),filedict2[line2][0],line2))   
            #print("--NOT---------------------------------------------------------------------")


    def mavgen_validate(xmlfile):
        """Uses lxml to validate an XML file. We define mavgen_validate
           here because it relies on the XML libs that were loaded in mavgen(), so it can't be called standalone"""
        xmlvalid = True
        try:
            with open(xmlfile, 'r') as f:
                xmldocument = etree.parse(f)
                xmlschema.assertValid(xmldocument)
                forbidden_names_re = re.compile("^(break$|case$|class$|catch$|const$|continue$|debugger$|default$|delete$|do$|else$|\
                                    export$|extends$|finally$|for$|function$|if$|import$|in$|instanceof$|let$|new$|\
                                    return$|super$|switch$|this$|throw$|try$|typeof$|var$|void$|while$|with$|yield$|\
                                    enum$|await$|implements$|package$|protected$|static$|interface$|private$|public$|\
                                    abstract$|boolean$|byte$|char$|double$|final$|float$|goto$|int$|long$|native$|\
                                    short$|synchronized$|transient$|volatile$).*", re.IGNORECASE)
                for element in xmldocument.iter('enum', 'entry', 'message', 'field'):
                    if forbidden_names_re.search(element.get('name')):
                        print("Validation error:", file=sys.stderr)
                        print("Element : %s at line : %s contains forbidden word" % (element.tag, element.sourceline), file=sys.stderr)
                        xmlvalid = False

            return xmlvalid
        except etree.XMLSchemaError:
            return False
        except etree.DocumentInvalid as err:
            sys.exit('ERROR: %s' % str(err.error_log))
        return True

    # Process all XML files, validating them as necessary.
    for fname in args:
        # only add each dialect file argument once.
        if fname in all_files:
            continue
        all_files.add(fname)

        if opts.validate:
            print("1: Validating %s" % fname)
            mavgen_validate(fname)
            try:
                idx2 = args2.index(fname)
            except ValueError:
                idx2 = -1
            #print("idx2 %s" % idx2)
            if idx2 >= 0:
                mavgen_crosscheck(fname,args2[idx2])
            else:
                #print("1: not yet in other folder",fname)
                pass
        else:
            print("1Validation skipped for %s." % fname)

        print("1: Parsing %s" % fname)
        xml.append(mavparse.MAVXML(fname, opts.wire_protocol))

    # Process all XML files, validating them as necessary.
    for fname in args2:
        # only add each dialect file argument once.
        if fname in all_files2:
            continue
        all_files2.add(fname)

        if opts.validate:
            print("2: Validating %s" % fname)
            mavgen_validate(fname)
            try:
                idx = args.index(fname)
            except ValueError:
                idx = -1

            #print("idx %s" % idx)
            if idx >= 0:
                mavgen_crosscheck(fname,args[idx])
            else:
                #print("2: not in other folder",fname)
                pass
        else:
            print("2Validation skipped for %s." % fname)

        print("2: Parsing %s" % fname)
        xml2.append(mavparse.MAVXML(fname, opts.wire_protocol))

    

    # expand includes
    expand_includes(type=1)
    expand_includes(type=2)
    update_includes()

    print("Found %u MAVLink message types in %u XML files" % (
        mavparse.total_msgs(xml), len(xml)))
    print("Found %u MAVLinkZ message types in %u XML files" % (
        mavparse.total_msgs(xml2), len(xml2)))
            

    # convert language option to lowercase and validate
    opts.language = opts.language.lower()
    if opts.language == 'python':
        from . import mavgen_python
        mavgen_python.generate(opts.output, xml)
    elif opts.language == 'c':
        from . import mavgen_c
        mavgen_c.generate(opts.output, xml)

    elif opts.language == 'xmldiff':
        #from . import mavgen_xml
        #mavgen_xml.generate(opts.output, xml)
        #mavgen_xml.generate(opts.output2, xml2)

        print("--NOT---------------------------------------------------------------------") 
        for line2 in globaldict2:
            if not line2 in globaldict1.keys():
                print("IN 1 NOT IN 2:FILE:%s LINE:%s %s" % (os.path.basename(globaldict2[line2][1]),globaldict2[line2][0],line2))   
        print("--NOT---------------------------------------------------------------------")
        for line1 in globaldict1:
            if not line1 in globaldict2.keys():
                print("IN 2 NOT IN 1:FILE:%s LINE:%s %s" % (os.path.basename(globaldict1[line1][1]),globaldict1[line1][0],line1))  
        print("--NOT---------------------------------------------------------------------")

        #print(globaldict1)

    elif opts.language == 'lua':
        from . import mavgen_lua
        mavgen_lua.generate(opts.output, xml)
    elif opts.language == 'wlua':
        from . import mavgen_wlua
        mavgen_wlua.generate(opts.output, xml)
    elif opts.language == 'cs':
        from . import mavgen_cs
        mavgen_cs.generate(opts.output, xml)
    elif (opts.language == 'javascript' ) or ( opts.language == 'javascript_stable' ):
        from . import mavgen_javascript_stable as mavgen_javascript
        mavgen_javascript.generate(opts.output, xml)
    elif opts.language == 'javascript_nextgen':
        from . import mavgen_javascript
        mavgen_javascript.generate(opts.output, xml)
    elif opts.language == 'typescript':
        from . import mavgen_typescript
        mavgen_typescript.generate(opts.output, xml)
    elif opts.language == 'objc':
        from . import mavgen_objc
        mavgen_objc.generate(opts.output, xml)
    elif opts.language == 'swift':
        from . import mavgen_swift
        mavgen_swift.generate(opts.output, xml)
    elif opts.language == 'java':
        from . import mavgen_java
        mavgen_java.generate(opts.output, xml)
    elif opts.language == 'c++11':
        from . import mavgen_cpp11
        mavgen_cpp11.generate(opts.output, xml)
    else:
        print("Unsupported language %s" % opts.language)

    return True


# build all the dialects in the dialects subpackage
class Opts(object):
    def __init__(self, output, wire_protocol=DEFAULT_WIRE_PROTOCOL, language=DEFAULT_LANGUAGE, validate=DEFAULT_VALIDATE, error_limit=DEFAULT_ERROR_LIMIT, strict_units=DEFAULT_STRICT_UNITS):
        self.wire_protocol = wire_protocol
        self.error_limit = error_limit
        self.language = language
        self.output = output
        self.validate = validate
        self.strict_units = strict_units


def mavgen_python_dialect(dialect, wire_protocol):
    '''generate the python code on the fly for a MAVLink dialect'''
    dialects = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'dialects')
    mdef = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'message_definitions')
    if wire_protocol == mavparse.PROTOCOL_0_9:
        py = os.path.join(dialects, 'v09', dialect + '.py')
        xml = os.path.join(dialects, 'v09', dialect + '.xml')
        if not os.path.exists(xml):
            xml = os.path.join(mdef, 'v0.9', dialect + '.xml')
    elif wire_protocol == mavparse.PROTOCOL_1_0:
        py = os.path.join(dialects, 'v10', dialect + '.py')
        xml = os.path.join(dialects, 'v10', dialect + '.xml')
        if not os.path.exists(xml):
            xml = os.path.join(mdef, 'v1.0', dialect + '.xml')
    else:
        py = os.path.join(dialects, 'v20', dialect + '.py')
        xml = os.path.join(dialects, 'v20', dialect + '.xml')
        if not os.path.exists(xml):
            xml = os.path.join(mdef, 'v1.0', dialect + '.xml')
    opts = Opts(py, wire_protocol)

    # Python 2 to 3 compatibility
    try:
        import StringIO as io
    except ImportError:
        import io

    # throw away stdout while generating
    stdout_saved = sys.stdout
    sys.stdout = io.StringIO()
    try:
        xml = os.path.relpath(xml)
        if not mavgen(opts, [xml]):
            sys.stdout = stdout_saved
            return False
    except Exception:
        sys.stdout = stdout_saved
        raise
    sys.stdout = stdout_saved
    return True

if __name__ == "__main__":
    raise DeprecationWarning("Executable was moved to pymavlink.tools.mavgen")
