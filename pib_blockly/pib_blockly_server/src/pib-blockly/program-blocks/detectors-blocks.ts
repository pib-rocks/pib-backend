import * as Blockly from "blockly";

export const visionBlocks =
    Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            type: "vision_describe_image",
            message0: "describe image in %1 write text to %2",
            args0: [
                {
                    type: "field_dropdown",
                    name: "LANGUAGE",
                    options: [
                        ["German", "de"],
                        ["English", "en"],
                    ],
                },
                {
                    type: "field_variable",
                    name: "RESULT",
                    variable: "image_description",
                    variableTypes: ["String"],
                    defaultType: "String",
                },
            ],
            previousStatement: null,
            nextStatement: null,
            colour: 200,
            tooltip:
                "Describes the current camera image with Vision AI and writes the text to a variable.",
            helpUrl: "",
        },
    ]);
